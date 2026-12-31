"""v2_bridge: ROS 2 遥测桥接、地图选择、自动录包开关、离线地图优化、Gazebo 3D 联动与断电安全日志接口。"""
from __future__ import annotations

from datetime import datetime
import io
import json
import math
import os
from pathlib import Path
import shutil
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time
import zipfile

import numpy as np
import yaml

WORKSPACE = Path(__file__).resolve().parents[2]
CONFIG_DIR = WORKSPACE / 'config'
LOGS_DIR = WORKSPACE / 'logs'
MAPS_DIR = WORKSPACE / 'maps'
REPORTS_DIR = WORKSPACE / 'tests' / 'reports'

CONFIG_FILES = ('hardware', 'navigation', 'sim', 'system')
SIM_ARENAS = ('rmul', 'rmuc', 'custom_room')
FASTDDS_SHM_PROFILE = CONFIG_DIR / 'fastdds_shm.xml'

_CONFIG_WRITE_LOCK = threading.Lock()
_CONFIG_CACHE_LOCK = threading.Lock()
_YAML_CACHE: dict[str, tuple[int, int, dict]] = {}
_QUOTA_LOCK = threading.Lock()

_ALLOWED_LOC_ACTIONS = frozenset({
    'reset_spawn', 'apply_pose', 'apply_candidate', 'trigger_match',
    'set_switches', 'reload_map', 'reset_zero', 'set_quick_params',
    'flush_auto_map', 'clear_auto_map',
})
_ALLOWED_NAV_ACTIONS = frozenset({
    'set_goal', 'clear_goal', 'set_lock', 'set_use_prior',
    'set_free_prior_clear', 'reload_map', 'set_quick_params',
    'set_obs_z_max', 'set_max_vel',
})


def strict_bool(value, default: bool | None = None, name: str = '布尔参数') -> bool:
    """Strictly parse boolean inputs (rejecting truthy string 'false' or numbers)."""
    if value is None:
        if default is not None:
            return default
        raise ValueError(f'{name} 不能为空')
    if type(value) is bool:
        return value
    raise ValueError(f'{name} 必须是布尔值 (true/false)，收到 {value!r}')


def _strict_finite_float(value, name: str, lo: float | None = None, hi: float | None = None) -> float:
    if type(value) is bool or not isinstance(value, (int, float)):
        raise ValueError(f'{name} 必须是有限数字，收到 {value!r}')
    v = float(value)
    if not math.isfinite(v):
        raise ValueError(f'{name} 不能为 NaN/Inf')
    if lo is not None and v < lo:
        raise ValueError(f'{name} 不能小于 {lo}')
    if hi is not None and v > hi:
        raise ValueError(f'{name} 不能大于 {hi}')
    return v


def _fsync_dir(directory: Path) -> None:
    try:
        dfd = os.open(str(directory), os.O_RDONLY)
        try:
            os.fsync(dfd)
        finally:
            os.close(dfd)
    except OSError:
        pass


def _write_text_atomic(dst: Path, content: str) -> None:
    """Power-safe atomic text write using unique temp file + fsync(file) + os.replace + fsync(dir)."""
    dst.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=f'.{dst.name}.', suffix='.tmp', dir=str(dst.parent))
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as fh:
            fh.write(content)
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp_name, dst)
        _fsync_dir(dst.parent)
        with _CONFIG_CACHE_LOCK:
            _YAML_CACHE.pop(str(dst.resolve()), None)
    except Exception:
        try:
            os.unlink(tmp_name)
        except OSError:
            pass
        raise


def _copy_file_atomic(src: Path, dst: Path) -> None:
    """Power-safe atomic binary file copy using unique temp file + fsync(file) + os.replace + fsync(dir)."""
    dst.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=f'.{dst.name}.', suffix='.tmp', dir=str(dst.parent))
    try:
        with src.open('rb') as fin, os.fdopen(fd, 'wb') as fout:
            shutil.copyfileobj(fin, fout, length=1024 * 1024)
            fout.flush()
            os.fsync(fout.fileno())
        os.replace(tmp_name, dst)
        _fsync_dir(dst.parent)
    except Exception:
        try:
            os.unlink(tmp_name)
        except OSError:
            pass
        raise


def _load_yaml_cached(name: str) -> dict:
    """mtime+size cached YAML loader for config/*.yaml (eliminates 4x disk YAML parse per 200ms state poll)."""
    if name not in CONFIG_FILES:
        raise ValueError(f'未知配置文件: {name}')
    ensure_configs()
    p = CONFIG_DIR / f'{name}.yaml'
    if not p.is_file():
        return {}
    key = str(p.resolve())
    st = p.stat()
    with _CONFIG_CACHE_LOCK:
        hit = _YAML_CACHE.get(key)
        if hit is not None and hit[0] == st.st_mtime_ns and hit[1] == st.st_size:
            return hit[2]
    parsed = yaml.safe_load(p.read_text(encoding='utf-8')) or {}
    if not isinstance(parsed, dict):
        parsed = {}
    with _CONFIG_CACHE_LOCK:
        _YAML_CACHE[key] = (st.st_mtime_ns, st.st_size, parsed)
    return parsed


def _clean_zombie_fastdds_shm() -> None:
    """Best-effort cleanup of orphaned /dev/shm/fastrtps_* zombie segments without affecting live nodes."""
    try:
        fastdds_bin = shutil.which('fastdds') or '/opt/ros/jazzy/bin/fastdds'
        if fastdds_bin and os.path.isfile(fastdds_bin):
            subprocess.run(
                [fastdds_bin, 'shm', 'clean'],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=3.0,
                check=False,
            )
    except Exception:
        pass


_MCAP_MAGIC = b'\x89MCAP0\r\n'


def _is_sealed_mcap(path: Path) -> bool:
    """Return True iff path is a complete sealed MCAP segment (8-byte magic at both start and end)."""
    try:
        if path.stat().st_size < 16:
            return False
        with path.open('rb') as fh:
            if fh.read(8) != _MCAP_MAGIC:
                return False
            fh.seek(-8, os.SEEK_END)
            return fh.read(8) == _MCAP_MAGIC
    except OSError:
        return False


def ensure_bag_metadata(bag_dir: Path) -> bool:
    """Auto-reindex power-cut MCAP bags: quarantine unsealed trailing *.mcap and rebuild metadata.yaml."""
    if (bag_dir / 'metadata.yaml').is_file():
        return True
    mcaps = sorted(bag_dir.glob('*.mcap'))
    if not mcaps:
        return False
    sealed = [p for p in mcaps if _is_sealed_mcap(p)]
    if not sealed:
        return False
    # Quarantine 0-byte / truncated in-flight trailing segment left by battery-pull/SIGKILL (never delete data).
    for p in mcaps:
        if p not in sealed:
            try:
                p.rename(p.with_suffix('.mcap.incomplete'))
            except OSError:
                pass
    env = _apply_local_dds_env(os.environ.copy())
    res = subprocess.run(
        ['ros2', 'bag', 'reindex', '-s', 'mcap', str(bag_dir)],
        cwd=str(WORKSPACE),
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        timeout=60.0,
        check=False,
    )
    if res.returncode != 0 or not (bag_dir / 'metadata.yaml').is_file():
        raise ValueError(f'断电录包自动重建索引失败（ros2 bag reindex）: {(res.stdout or "").strip()[-300:]}')
    return True


def _get_logs_dir() -> Path:
    """Resolve logs root from config/system.yaml (confined inside workspace)."""
    try:
        cfg = _load_yaml_cached('system')
        raw = str((cfg.get('logging') or {}).get('logs_root', '') or '').strip()
        if raw:
            cand = (WORKSPACE / raw).resolve()
            if _is_under_workspace(cand) and cand != WORKSPACE:
                return cand
    except Exception:
        pass
    return LOGS_DIR


def _apply_local_dds_env(env: dict[str, str]) -> dict[str, str]:
    """Configure pure-SHM FastDDS transport (works on dual-NIC robots & WSL2 mirrored mode)."""
    env.pop('ROS_LOCALHOST_ONLY', None)
    env.setdefault('ROS_AUTOMATIC_DISCOVERY_RANGE', 'SUBNET')
    if FASTDDS_SHM_PROFILE.is_file():
        env.setdefault('FASTRTPS_DEFAULT_PROFILES_FILE', str(FASTDDS_SHM_PROFILE))
    return env


def _is_under_workspace(path: Path) -> bool:
    try:
        path.resolve().relative_to(WORKSPACE.resolve())
        return True
    except ValueError:
        return False


def ensure_configs() -> None:
    for name in CONFIG_FILES:
        tpl = CONFIG_DIR / f'{name}.default.yaml'
        dst = CONFIG_DIR / f'{name}.yaml'
        if tpl.is_file() and not dst.is_file():
            shutil.copyfile(tpl, dst)


def load_config_text(name: str) -> str:
    if name not in CONFIG_FILES:
        raise ValueError(f'未知配置文件: {name}')
    ensure_configs()
    p = CONFIG_DIR / f'{name}.yaml'
    return p.read_text(encoding='utf-8') if p.is_file() else ''


def save_config_text(name: str, content: str) -> dict:
    if name not in CONFIG_FILES:
        raise ValueError(f'未知配置文件: {name}')
    parsed = yaml.safe_load(content)
    if not isinstance(parsed, dict):
        raise ValueError('YAML 根节点必须是键值映射')
    ensure_configs()
    dst = CONFIG_DIR / f'{name}.yaml'
    with _CONFIG_WRITE_LOCK:
        _write_text_atomic(dst, content)
    return {'saved': str(dst.relative_to(WORKSPACE)), 'keys': list(parsed.keys())}


def get_nav_arena() -> dict:
    try:
        cfg = _load_yaml_cached('navigation')
        arena = cfg.get('arena') or {}
        sp = arena.get('spawn_pose_self') or [1.25, 1.25, 1.5708]
        if not isinstance(sp, (list, tuple)) or len(sp) != 3:
            sp = [1.25, 1.25, 1.5708]
        return {
            'name': str(arena.get('name', 'rmul_2027')),
            'length_m': float(arena.get('length_m', 8.0)),
            'width_m': float(arena.get('width_m', 12.0)),
            'spawn_pose_self': [float(sp[0]), float(sp[1]), float(sp[2])],
            'prior_map_dir': str(arena.get('prior_map_dir', 'maps/rmul/RMUL2027_3V3_V1.0.0_terrain')),
            'terrain_file': str(arena.get('terrain_file', 'maps/rmul/RMUL2027_3V3_V1.0.0_terrain/terrain.bin')),
        }
    except Exception:
        return {
            'name': 'rmul_2027',
            'length_m': 8.0,
            'width_m': 12.0,
            'spawn_pose_self': [1.25, 1.25, 1.5708],
            'prior_map_dir': 'maps/rmul/RMUL2027_3V3_V1.0.0_terrain',
            'terrain_file': 'maps/rmul/RMUL2027_3V3_V1.0.0_terrain/terrain.bin',
        }


def list_selectable_maps() -> dict:
    items = []
    if MAPS_DIR.is_dir():
        for p in sorted(MAPS_DIR.rglob('*')):
            if not p.is_dir():
                continue
            has_prior = (p / 'prior_low.pcd').is_file() or (p / 'map.pcd').is_file()
            tbin = p / 'terrain.bin'
            if not tbin.is_file():
                for sub in (p / 'terrain' / 'terrain.bin', p / 'terrain_web' / 'terrain.bin'):
                    if sub.is_file():
                        tbin = sub
                        break
            has_terrain = tbin.is_file()
            if has_prior or has_terrain:
                rel_dir = str(p.relative_to(WORKSPACE))
                rel_terrain = str(tbin.relative_to(WORKSPACE)) if has_terrain else ''
                lower = rel_dir.lower()
                if lower.startswith('maps/custom/') or '/custom/' in f'/{lower}/':
                    venue = 'custom'
                    short_name = p.name
                    venue_tag = '自定义'
                elif 'rmuc' in lower:
                    venue = 'rmuc'
                    short_name = p.name
                    venue_tag = '7V7'
                elif 'rmul' in lower or 'cad_rmul' in lower:
                    venue = 'rmul'
                    short_name = p.name
                    venue_tag = '3V3'
                else:
                    venue = 'custom'
                    short_name = p.name
                    venue_tag = '地图'
                edit_source = ''
                for cand in (
                    p / 'annotation.surf.npz',
                    p / 'auto_terrain.surf.npz',
                    p / 'map_full.pcd',
                    p / 'prior_low.pcd',
                    p / 'map.pcd',
                ):
                    if cand.is_file():
                        edit_source = str(cand.relative_to(WORKSPACE))
                        break
                try:
                    mtime = max(
                        (f.stat().st_mtime for f in (tbin, p / 'prior_low.pcd', p / 'map_full.pcd') if f.is_file()),
                        default=p.stat().st_mtime,
                    )
                except OSError:
                    mtime = 0.0
                label_tags = []
                if has_prior:
                    label_tags.append('点云')
                if has_terrain:
                    label_tags.append('地形')
                items.append({
                    'map_dir': rel_dir,
                    'terrain_file': rel_terrain,
                    'has_prior': has_prior,
                    'has_terrain': has_terrain,
                    'venue': venue,
                    'short_name': short_name,
                    'edit_source': edit_source,
                    'mtime': mtime,
                    'label': f'[{venue_tag}] {short_name}（{"+".join(label_tags)} · {rel_dir}）',
                })
    # Sort: newest modified first within each venue so freshly saved custom maps appear right at the top
    items.sort(key=lambda x: (-float(x.get('mtime', 0.0)), x['map_dir']))
    return {'current': get_nav_arena(), 'maps': items}


def _ensure_prior_pcd(map_dir_path: Path) -> None:
    """若所选地形目录缺少 prior_low.pcd，则自动从 terrain.msgpack 合成墙体先验点云 (Fix P0-1)。"""
    if not _is_under_workspace(map_dir_path) or not map_dir_path.is_dir():
        return
    if (map_dir_path / 'prior_low.pcd').is_file() or (map_dir_path / 'map.pcd').is_file():
        return
    tmsg = map_dir_path / 'terrain.msgpack'
    if tmsg.is_file():
        try:
            from nav_terrain.terrain_map import TerrainMap
            from nav_terrain.terrain_v2 import write_prior_low_pcd_from_terrain
            tm = TerrainMap.load(tmsg)
            write_prior_low_pcd_from_terrain(map_dir_path / 'prior_low.pcd', tm)
        except Exception:
            pass


def _validate_terrain_bin(tpath: Path) -> tuple[int, int, float, float, float]:
    """Validate PNAVTRN2 header, payload byte length, and finite header floats."""
    if not _is_under_workspace(tpath) or not tpath.is_file():
        raise ValueError(f'地形文件不存在或越界: {tpath}')
    raw = tpath.read_bytes()
    if len(raw) < 36 or raw[:8] != b'PNAVTRN2':
        raise ValueError(f'无效的 PNAVTRN2 地形文件头: {tpath.name}')
    ver, w, h, res, ox, oy, margin = struct.unpack('<IIIffff', raw[8:36])
    if ver != 2 or w <= 0 or h <= 0 or w * h > 40_000_000:
        raise ValueError(f'无效的地形栅格尺寸: ver={ver}, {w}x{h}')
    if not all(math.isfinite(v) for v in (res, ox, oy, margin)) or res <= 1e-4 or margin < 0.0 or margin > 10.0:
        raise ValueError(f'地形文件头含非法数值: res={res}, margin={margin}')
    expected_bytes = 36 + w * h * 14
    if len(raw) < expected_bytes:
        raise ValueError(f'地形文件截断: {len(raw)} < {expected_bytes}')
    return int(w), int(h), float(res), float(ox), float(oy)


_PCD_BOUNDS_CACHE: dict[str, tuple[tuple[int, int], tuple[float, float, float, float, np.ndarray]]] = {}


def _get_pcd_bounds_and_sample_xy(pcd_path: Path) -> tuple[float, float, float, float, np.ndarray] | None:
    if not pcd_path.is_file():
        return None
    st = pcd_path.stat()
    key = str(pcd_path.resolve())
    sig = (int(st.st_mtime_ns), int(st.st_size))
    cached = _PCD_BOUNDS_CACHE.get(key)
    if cached and cached[0] == sig:
        return cached[1]
    try:
        nav_terrain_src = str(WORKSPACE / 'src' / 'navigation' / 'nav_terrain')
        if nav_terrain_src not in sys.path:
            sys.path.insert(0, nav_terrain_src)
        from nav_terrain.point_cloud import read_pcd
        pts = read_pcd(pcd_path)
        if len(pts) == 0:
            return None
        step = max(1, len(pts) // 2000)
        sample_xy = np.ascontiguousarray(pts[::step, :2], dtype=np.float32)
        bounds = (
            float(pts[:, 0].min()), float(pts[:, 0].max()),
            float(pts[:, 1].min()), float(pts[:, 1].max()),
            sample_xy,
        )
        _PCD_BOUNDS_CACHE[key] = (sig, bounds)
        return bounds
    except Exception:
        return None


_OVERLAY_CACHE: dict[str, tuple[tuple[int, int, str, int, int], dict]] = {}
_REPLAY_BAGS_CACHE: tuple[float, list[dict]] = (0.0, [])
_REPLAY_BAGS_LOCK = threading.Lock()


def check_map_frame_alignment(
    arena: dict,
    t_ox: float,
    t_oy: float,
    t_span_x: float,
    t_span_y: float,
    label_grid: np.ndarray | None = None,
    res: float = 0.05,
) -> dict:
    """Detect real coordinate frame mismatch between prior_low.pcd (localization) and terrain.bin (navigation).

    Checks both outer-bounds overflow and (when label_grid is provided) obstacle-neighborhood hit rate so
    in-bounds shifts (1-1.6m) and 90/180-deg rotations are caught without false alarms on indoor scans.
    """
    mdir = (WORKSPACE / arena['prior_map_dir']).resolve()
    if not _is_under_workspace(mdir):
        return {'frame_mismatch': False, 'frame_mismatch_msg': ''}
    p = mdir / 'prior_low.pcd'
    if not p.is_file():
        p = mdir / 'map.pcd'
    pb = _get_pcd_bounds_and_sample_xy(p)
    if pb is None:
        return {'frame_mismatch': False, 'frame_mismatch_msg': ''}
    px0, px1, py0, py1, sample_xy = pb
    tx0, tx1 = t_ox, t_ox + t_span_x
    ty0, ty1 = t_oy, t_oy + t_span_y
    margin = 0.60
    outside = (
        (sample_xy[:, 0] < tx0 - margin) | (sample_xy[:, 0] > tx1 + margin) |
        (sample_xy[:, 1] < ty0 - margin) | (sample_xy[:, 1] > ty1 + margin)
    )
    out_ratio = float(np.mean(outside)) if len(sample_xy) > 0 else 0.0
    max_over = max(
        0.0,
        tx0 - px0, px1 - tx1,
        ty0 - py0, py1 - ty1,
    )
    obs_miss_ratio = 0.0
    if label_grid is not None and label_grid.ndim == 2 and res > 1e-4 and len(sample_xy) >= 40:
        h, w = label_grid.shape
        # Obstacle/wall or valid non-flat boundary cells within +/-0.40m neighborhood
        wall_mask = (label_grid == 1) | (label_grid == 7)
        if int(np.count_nonzero(wall_mask)) >= 20:
            from scipy import ndimage
            dil_r = max(2, int(round(0.45 / res)))
            near_wall = ndimage.maximum_filter(wall_mask, size=2 * dil_r + 1)
            cols = np.floor((sample_xy[:, 0] - t_ox) / res).astype(np.int64)
            rows = np.floor((sample_xy[:, 1] - t_oy) / res).astype(np.int64)
            in_grid = (cols >= 0) & (cols < w) & (rows >= 0) & (rows < h)
            hits = np.zeros(len(sample_xy), dtype=bool)
            if in_grid.any():
                hits[in_grid] = near_wall[rows[in_grid], cols[in_grid]]
            obs_miss_ratio = 1.0 - float(np.mean(hits))

    if out_ratio > 0.08 or max_over > 1.5 or obs_miss_ratio > 0.45:
        pcx, pcy = 0.5 * (px0 + px1), 0.5 * (py0 + py1)
        tcx, tcy = 0.5 * (tx0 + tx1), 0.5 * (ty0 + ty1)
        dc = math.hypot(pcx - tcx, pcy - tcy)
        reason = (
            f'有 {obs_miss_ratio * 100:.0f}% 墙体点未落入地形障碍邻域'
            if obs_miss_ratio > 0.45
            else f'有 {out_ratio * 100:.0f}% 点超出地形范围（最大越界 {max_over:.2f}m）'
        )
        msg = (
            f'坐标系未同步：定位点云 {p.name} {reason}'
            f'（中心偏差 {dc:.2f}m；点云 X[{px0:.1f},{px1:.1f}] Y[{py0:.1f},{py1:.1f}] '
            f'vs 地形 X[{tx0:.1f},{tx1:.1f}] Y[{ty0:.1f},{ty1:.1f}]）。请在「地形标注」页点击「一键保存并导出地图」重新同步。'
        )
        return {'frame_mismatch': True, 'frame_mismatch_msg': msg}
    return {'frame_mismatch': False, 'frame_mismatch_msg': ''}


def _patch_navigation_yaml(updates: dict[str, str]) -> None:
    """Atomically update top-level/nested scalar keys in config/navigation.yaml while preserving comments."""
    ensure_configs()
    p = CONFIG_DIR / 'navigation.yaml'
    with _CONFIG_WRITE_LOCK:
        lines = p.read_text(encoding='utf-8').splitlines()
        for i, line in enumerate(lines):
            s = line.lstrip()
            if not s or s.startswith('#'):
                continue
            indent = line[:len(line) - len(s)]
            for k, v in updates.items():
                if s.startswith(f'{k}:'):
                    comment = ''
                    if '#' in s:
                        comment = '  #' + s.split('#', 1)[1]
                    lines[i] = f'{indent}{k}: {v}{comment}'
                    break
        _write_text_atomic(p, '\n'.join(lines) + '\n')


def _pick_custom_spawn(tpath: Path, ox: float, oy: float, res: float, w: int, h: int) -> str:
    """Pick a safe FLAT spawn pose inside a custom terrain.bin (preferring near (0, 0) with >=0.35m clearance)."""
    try:
        raw = tpath.read_bytes()
        n = w * h
        if len(raw) >= 36 + n:
            label = np.frombuffer(raw, dtype='<u1', count=n, offset=36).reshape((h, w))
            flat = (label == 0)
            if flat.any():
                from scipy import ndimage
                dist_m = ndimage.distance_transform_edt(flat) * res
                # Prefer (0, 0) directly when it sits inside clear FLAT floor
                c0 = int(math.floor((0.0 - ox) / res))
                r0 = int(math.floor((0.0 - oy) / res))
                if 0 <= c0 < w and 0 <= r0 < h and dist_m[r0, c0] >= 0.35:
                    return '[0.00, 0.00, 0.0000]'
                safe = dist_m >= 0.35
                cand = safe if safe.any() else flat
                rr, cc = np.nonzero(cand)
                xs = ox + (cc.astype(np.float64) + 0.5) * res
                ys = oy + (rr.astype(np.float64) + 0.5) * res
                if safe.any():
                    idx = int(np.argmin(xs * xs + ys * ys))
                else:
                    idx = int(np.argmax(dist_m[rr, cc]))
                return f'[{xs[idx]:.2f}, {ys[idx]:.2f}, 0.0000]'
    except Exception:
        pass
    return f'[{ox + 0.5 * w * res:.2f}, {oy + 0.5 * h * res:.2f}, 0.0000]'


def select_active_map(map_dir: str, terrain_file: str = '') -> dict:
    ensure_configs()
    map_dir = str(map_dir or '').strip()
    terrain_file = str(terrain_file or '').strip()
    if not map_dir:
        raise ValueError('地图目录不能为空')
    mpath = (WORKSPACE / map_dir).resolve()
    if not _is_under_workspace(mpath) or mpath == WORKSPACE or not mpath.is_dir():
        raise ValueError(f'地图目录不存在或非法: {map_dir}')
    map_dir = str(mpath.relative_to(WORKSPACE))

    _ensure_prior_pcd(mpath)
    if terrain_file:
        tpath = (WORKSPACE / terrain_file).resolve()
        if not _is_under_workspace(tpath) or not tpath.is_file():
            raise ValueError(f'地形文件不存在或越界: {terrain_file}')
        terrain_file = str(tpath.relative_to(WORKSPACE))
    else:
        for cand in (mpath / 'terrain.bin', mpath / 'terrain' / 'terrain.bin', mpath / 'terrain_web' / 'terrain.bin'):
            if cand.is_file():
                terrain_file = str(cand.relative_to(WORKSPACE))
                break

    if not terrain_file:
        raise ValueError(f'所选地图目录中未找到有效的 terrain.bin: {map_dir}（可先在「地图与离线优化」页一键自动生成地形，或在「地形标注」页导出）')
    tpath_abs = (WORKSPACE / terrain_file).resolve()
    w, h, res, ox, oy = _validate_terrain_bin(tpath_abs)
    span_x = w * res
    span_y = h * res

    lower_dir = map_dir.lower()
    is_custom = ('/custom/' in f'/{lower_dir}/') or lower_dir.startswith('maps/custom')
    is_rmuc = (not is_custom) and (('rmuc' in lower_dir) or (max(span_x, span_y) > 20.0))
    is_rmul = (not is_custom) and (('rmul' in lower_dir) or ('cad_rmul' in lower_dir))
    if is_rmuc:
        length_m = round(span_x, 1)
        width_m = round(span_y, 1)
        arena_name = 'rmuc_2027'
        if span_x >= span_y:
            sx = round(ox + 4.5, 2)
            sy = round(oy + 0.5 * span_y, 2)
            syaw = 0.0
        else:
            sx = round(ox + 0.5 * span_x, 2)
            sy = round(oy + 4.5, 2)
            syaw = 1.5708
        spawn_str = f'[{sx:.2f}, {sy:.2f}, {syaw:.4f}]'
    elif is_rmul and span_x < 10.5 and span_y > 10.5:
        length_m, width_m = 8.0, 12.0
        arena_name = 'rmul_2027'
        if abs(ox) <= 1.0 and abs(oy) <= 1.0:
            spawn_str = '[1.25, 1.25, 1.5708]'
        else:
            spawn_str = f'[{ox + 1.55:.2f}, {oy + 1.55:.2f}, 1.5708]'
    elif is_rmul and span_x > 10.5 and span_y < 10.5:
        length_m, width_m = 12.0, 8.0
        arena_name = 'rmul_2027'
        if abs(ox) <= 1.0 and abs(oy) <= 1.0:
            spawn_str = '[1.25, 6.75, 0.0]'
        else:
            spawn_str = f'[{ox + 1.55:.2f}, {oy + span_y - 1.55:.2f}, 0.0]'
    else:
        import re
        safe_tag = re.sub(r'[^A-Za-z0-9_]+', '_', mpath.name).strip('_') or 'room'
        length_m = round(max(2.0, span_x), 1)
        width_m = round(max(2.0, span_y), 1)
        arena_name = f'custom_{safe_tag}'
        spawn_str = _pick_custom_spawn(tpath_abs, ox, oy, res, w, h)

    _patch_navigation_yaml({
        'name': arena_name,
        'prior_map_dir': map_dir,
        'terrain_file': terrain_file or f'{map_dir}/terrain.bin',
        'length_m': f'{length_m:.1f}',
        'width_m': f'{width_m:.1f}',
        'spawn_pose_self': spawn_str,
    })
    return {'ok': True, 'current': get_nav_arena()}


def load_terrain_overlay() -> dict:
    arena = get_nav_arena()
    tpath = (WORKSPACE / arena['terrain_file']).resolve()
    out = {
        'length_m': arena['length_m'],
        'width_m': arena['width_m'],
        'prior_map_dir': arena['prior_map_dir'],
        'terrain_file': arena['terrain_file'],
        'tunnel_pts': [],
        'trigger_pts': [],
    }
    if not _is_under_workspace(tpath) or not tpath.is_file():
        return out
    t_st = tpath.stat()
    mdir = (WORKSPACE / arena['prior_map_dir']).resolve()
    p_prior = mdir / 'prior_low.pcd'
    if not p_prior.is_file():
        p_prior = mdir / 'map.pcd'
    p_sig = (int(p_prior.stat().st_mtime_ns), int(p_prior.stat().st_size)) if p_prior.is_file() else (0, 0)
    cache_key = str(tpath)
    cache_sig = (int(t_st.st_mtime_ns), int(t_st.st_size), str(arena['prior_map_dir']), p_sig[0], p_sig[1])
    cached = _OVERLAY_CACHE.get(cache_key)
    if cached is not None and cached[0] == cache_sig:
        return dict(cached[1])

    raw = tpath.read_bytes()
    if len(raw) < 36 or raw[:8] != b'PNAVTRN2':
        return out
    ver, w, h, res, ox, oy, _margin = struct.unpack('<IIIffff', raw[8:36])
    if ver != 2 or w <= 0 or h <= 0:
        return out
    out['origin_x'] = round(float(ox), 4)
    out['origin_y'] = round(float(oy), 4)
    out['span_x'] = round(float(w * res), 4)
    out['span_y'] = round(float(h * res), 4)
    n = w * h
    if len(raw) < 36 + 2 * n:
        out.update(check_map_frame_alignment(arena, float(ox), float(oy), float(w * res), float(h * res)))
        return out
    label = np.frombuffer(raw, dtype='<u1', count=n, offset=36).reshape((h, w))
    trigger = np.frombuffer(raw, dtype='<u1', count=n, offset=36 + n).reshape((h, w))
    out.update(check_map_frame_alignment(arena, float(ox), float(oy), float(w * res), float(h * res), label, float(res)))

    tr, tc = np.where(label == 7)
    if len(tr) > 0:
        step = max(1, len(tr) // 350)
        out['tunnel_pts'] = [
            [round(float(ox + (c + 0.5) * res), 2), round(float(oy + (r + 0.5) * res), 2)]
            for r, c in zip(tr[::step], tc[::step])
        ]
    gr, gc = np.where((trigger > 0) & (label != 7) & (label != 1))
    if len(gr) > 0:
        step = max(1, len(gr) // 450)
        out['trigger_pts'] = [
            [round(float(ox + (c + 0.5) * res), 2), round(float(oy + (r + 0.5) * res), 2)]
            for r, c in zip(gr[::step], gc[::step])
        ]
    if len(_OVERLAY_CACHE) > 16:
        _OVERLAY_CACHE.clear()
    _OVERLAY_CACHE[cache_key] = (cache_sig, dict(out))
    return out


def get_nav_switches() -> dict:
    try:
        cfg = _load_yaml_cached('navigation')
        sw = cfg.get('switches') or {}
        pc = cfg.get('perception') or {}
        return {
            'use_prior_terrain_map': bool(sw.get('use_prior_terrain_map', True)),
            'match_on_startup': bool(sw.get('match_on_startup', True)),
            'continuous_match_correction': bool(sw.get('continuous_match_correction', True)),
            'allow_free_prior_ray_clear': bool(pc.get('allow_free_prior_ray_clear', False)),
        }
    except Exception:
        return {
            'use_prior_terrain_map': True,
            'match_on_startup': True,
            'continuous_match_correction': True,
            'allow_free_prior_ray_clear': False,
        }


def set_nav_switches(updates: dict) -> dict:
    ensure_configs()
    p = CONFIG_DIR / 'navigation.yaml'
    with _CONFIG_WRITE_LOCK:
        cur = get_nav_switches()
        for k in ('use_prior_terrain_map', 'match_on_startup', 'continuous_match_correction', 'allow_free_prior_ray_clear'):
            if k in updates:
                cur[k] = strict_bool(updates[k], name=k)
        lines = p.read_text(encoding='utf-8').splitlines()
        found_free_clear = False
        for i, line in enumerate(lines):
            stripped = line.lstrip()
            if not stripped or stripped.startswith('#'):
                continue
            indent = line[:len(line) - len(stripped)]
            for k, v in cur.items():
                if stripped.startswith(f'{k}:'):
                    if k == 'allow_free_prior_ray_clear':
                        found_free_clear = True
                    comment = ''
                    if '#' in stripped:
                        comment = '  #' + stripped.split('#', 1)[1]
                    lines[i] = f'{indent}{k}: {"true" if v else "false"}{comment}'
                    break
        if not found_free_clear:
            val = 'true' if cur['allow_free_prior_ray_clear'] else 'false'
            inserted = False
            for i, line in enumerate(lines):
                if line.lstrip().startswith('near_override_radius_m:'):
                    indent = line[:len(line) - len(line.lstrip())]
                    lines.insert(i + 1, f'{indent}allow_free_prior_ray_clear: {val}  # 允许3D障碍带射线持续穿透后临时清除已搬走的实体先验障碍')
                    inserted = True
                    break
            if not inserted:
                for i, line in enumerate(lines):
                    if line.strip() == 'perception:':
                        lines.insert(i + 1, f'  allow_free_prior_ray_clear: {val}  # 允许3D障碍带射线持续穿透后临时清除已搬走的实体先验障碍')
                        inserted = True
                        break
            if not inserted:
                lines.append(f'perception:\n  allow_free_prior_ray_clear: {val}')
        _write_text_atomic(p, '\n'.join(lines) + '\n')
    return cur


def get_quick_params() -> dict:
    """读取常用快速调节参数：障碍物最大高度、匹配过滤高度与最大平移速度上限。"""
    try:
        cfg = _load_yaml_cached('navigation')
        pc = cfg.get('perception') or {}
        mt = cfg.get('matcher') or {}
        ct = cfg.get('controller') or {}
        obs_z = float(pc.get('normal_obs_z_max_m', 0.21))
        match_z = float(mt.get('match_z_max_m', 0.50))
        max_vel = float(ct.get('max_vel_xy_mps', 2.20))
        return {
            'obs_z_max_m': round(obs_z, 3),
            'match_z_max_m': round(match_z, 3),
            'max_vel_xy_mps': round(max_vel, 2),
        }
    except Exception:
        return {'obs_z_max_m': 0.21, 'match_z_max_m': 0.50, 'max_vel_xy_mps': 2.20}


def set_quick_params(updates: dict) -> dict:
    """校验并原子持久化常用快速参数到 config/navigation.yaml。"""
    ensure_configs()
    cur = get_quick_params()
    yaml_updates: dict[str, str] = {}
    if 'obs_z_max_m' in updates and updates['obs_z_max_m'] is not None:
        val = _strict_finite_float(updates['obs_z_max_m'], '障碍物最大高度', 0.10, 2.00)
        cur['obs_z_max_m'] = round(val, 3)
        yaml_updates['normal_obs_z_max_m'] = f'{cur["obs_z_max_m"]:.2f}'
        yaml_updates['duck_obs_z_max_m'] = f'{cur["obs_z_max_m"]:.2f}'
    if 'match_z_max_m' in updates and updates['match_z_max_m'] is not None:
        val = _strict_finite_float(updates['match_z_max_m'], '匹配过滤高度', 0.15, 3.00)
        cur['match_z_max_m'] = round(val, 3)
        yaml_updates['match_z_max_m'] = f'{cur["match_z_max_m"]:.2f}'
    if 'max_vel_xy_mps' in updates and updates['max_vel_xy_mps'] is not None:
        val = _strict_finite_float(updates['max_vel_xy_mps'], '最大平移速度', 0.25, 3.50)
        cur['max_vel_xy_mps'] = round(val, 2)
        yaml_updates['max_vel_xy_mps'] = f'{cur["max_vel_xy_mps"]:.2f}'
    if yaml_updates:
        _patch_navigation_yaml(yaml_updates)
    return cur


def get_auto_record() -> bool:
    try:
        cfg = _load_yaml_cached('system')
        return bool((cfg.get('logging') or {}).get('bag_auto_record', True))
    except Exception:
        return True


def set_auto_record(enabled: bool) -> dict:
    ensure_configs()
    p = CONFIG_DIR / 'system.yaml'
    with _CONFIG_WRITE_LOCK:
        raw = p.read_text(encoding='utf-8') if p.is_file() else ''
        lines = raw.splitlines()
        val = 'true' if enabled else 'false'
        replaced = False
        for i, line in enumerate(lines):
            stripped = line.lstrip()
            if stripped.startswith('bag_auto_record:'):
                indent = line[:len(line) - len(stripped)]
                comment = ''
                if '#' in stripped:
                    comment = '  #' + stripped.split('#', 1)[1]
                lines[i] = f'{indent}bag_auto_record: {val}{comment}'
                replaced = True
                break
        if not replaced:
            cfg = yaml.safe_load(raw) or {}
            cfg.setdefault('logging', {})['bag_auto_record'] = bool(enabled)
            out = yaml.safe_dump(cfg, allow_unicode=True, sort_keys=False)
        else:
            out = '\n'.join(lines) + '\n'
        _write_text_atomic(p, out)
    return {'ok': True, 'auto_record': bool(enabled)}


def get_sim_arena() -> str:
    try:
        cfg = _load_yaml_cached('sim')
        val = str(cfg.get('arena', '')).strip().lower()
        if val in SIM_ARENAS:
            return val
    except Exception:
        pass
    nav_name = str(get_nav_arena().get('name', '')).lower()
    return 'rmuc' if 'rmuc' in nav_name else 'rmul'


def set_sim_arena(arena: str) -> dict:
    val = str(arena or '').strip().lower()
    if val not in SIM_ARENAS:
        raise ValueError(f'无效的仿真场地: {arena}（仅支持 rmul、rmuc 或 custom_room）')
    ensure_configs()
    p = CONFIG_DIR / 'sim.yaml'
    with _CONFIG_WRITE_LOCK:
        raw = p.read_text(encoding='utf-8') if p.is_file() else ''
        lines = raw.splitlines()
        replaced = False
        for i, line in enumerate(lines):
            stripped = line.lstrip()
            if stripped.startswith('arena:') and not stripped.startswith('arena_'):
                indent = line[:len(line) - len(stripped)]
                comment = ''
                if '#' in stripped:
                    comment = '  #' + stripped.split('#', 1)[1]
                lines[i] = f'{indent}arena: {val}{comment}'
                replaced = True
                break
        if not replaced:
            insert_at = 0
            for i, line in enumerate(lines):
                if line.lstrip().startswith('arena_stl:'):
                    insert_at = i
                    break
            lines.insert(insert_at, f'arena: {val}                       # Gazebo 仿真场地：rmul (3v3) | rmuc (7v7) | custom_room')
        out = '\n'.join(lines) + '\n'
        _write_text_atomic(p, out)
    return {'ok': True, 'sim_arena': val}


def collect_terrain_catalog() -> dict:
    from .terrain import field_references, terrain_sources

    sources = terrain_sources()
    maps_list: list[str] = []
    terrain_dirs: list[str] = []
    if MAPS_DIR.is_dir():
        for p in sorted(MAPS_DIR.rglob('*')):
            if p.is_dir():
                rel = str(p.relative_to(WORKSPACE))
                if (p / 'prior_low.pcd').is_file() or (p / 'map.pcd').is_file() or (p / 'clouds').is_dir() or (p / 'keyframes').is_dir():
                    maps_list.append(rel)
                if (p / 'terrain.json').is_file() or (p / 'terrain.bin').is_file():
                    terrain_dirs.append(rel)
    if LOGS_DIR.is_dir():
        for sub in sorted([d for d in LOGS_DIR.iterdir() if d.is_dir()], reverse=True)[:15]:
            for fname in ('map_full.pcd', 'prior_low.pcd'):
                ap = sub / 'auto_map' / fname
                if ap.is_file():
                    sources.append(str(ap.relative_to(WORKSPACE)))
    refs = field_references(sources)
    return {
        'maps': sorted(set(maps_list)),
        'terrain': sorted(set(terrain_dirs)),
        'terrain_sources': sources,
        'terrain_references': refs,
    }


def enforce_logs_quota(protected: set[Path] | None = None) -> dict:
    logs_root = _get_logs_dir()
    logs_root.mkdir(parents=True, exist_ok=True)
    max_gb, keep_sessions = 10.0, 30
    try:
        sys_cfg = yaml.safe_load(load_config_text('system')) or {}
        max_gb = float(sys_cfg.get('logging', {}).get('logs_max_gb', 10.0))
        keep_sessions = int(sys_cfg.get('logging', {}).get('logs_keep_sessions', 30))
    except Exception:
        pass
    protected_resolved = {p.resolve() for p in (protected or set())}

    def _safe_mtime(p: Path) -> float:
        try:
            return p.stat().st_mtime
        except OSError:
            return 0.0

    def _is_protected(d: Path) -> bool:
        try:
            rd = d.resolve()
        except OSError:
            return False
        for prot in protected_resolved:
            if rd == prot or prot.is_relative_to(rd):
                return True
        return False

    with _QUOTA_LOCK:
        sessions = sorted([p for p in logs_root.iterdir() if p.is_dir()], key=_safe_mtime)
        removed = []

        def total_bytes() -> int:
            acc = 0
            for d in sessions:
                if not d.exists():
                    continue
                try:
                    for f in d.rglob('*'):
                        try:
                            if f.is_file():
                                acc += f.stat().st_size
                        except OSError:
                            continue
                except OSError:
                    continue
            return acc

        while len(sessions) > keep_sessions or total_bytes() > max_gb * (1024 ** 3):
            if len(sessions) <= 1:
                break
            victim_idx = next((i for i, d in enumerate(sessions) if not _is_protected(d)), None)
            if victim_idx is None:
                break
            oldest = sessions.pop(victim_idx)
            shutil.rmtree(oldest, ignore_errors=True)
            removed.append(oldest.name)
        return {'sessions': len(sessions), 'removed': removed}


def list_reports() -> list[dict]:
    out = []
    if not REPORTS_DIR.is_dir():
        return out
    for sub in sorted(REPORTS_DIR.iterdir()):
        if not sub.is_dir():
            continue
        files = sorted(f.name for f in sub.iterdir() if f.is_file() and f.suffix.lower() in ('.png', '.gif', '.html', '.json'))
        if files:
            out.append({'name': sub.name, 'files': files})
    return out


def list_replayable_bags() -> list[dict]:
    """Scan logs/ and real_car_bag/ for MCAP bags (cached 4s with singleflight lock)."""
    global _REPLAY_BAGS_CACHE
    now = time.time()
    if now - _REPLAY_BAGS_CACHE[0] < 4.0:
        return list(_REPLAY_BAGS_CACHE[1])
    with _REPLAY_BAGS_LOCK:
        now = time.time()
        if now - _REPLAY_BAGS_CACHE[0] < 4.0:
            return list(_REPLAY_BAGS_CACHE[1])
        out = _scan_replayable_bags()
        _REPLAY_BAGS_CACHE = (time.time(), out)
        return list(out)


def _scan_replayable_bags() -> list[dict]:
    """Scan logs/ and real_car_bag/ for MCAP bags (including power-cut bags lacking metadata.yaml)."""
    out: list[dict] = []
    seen: set[Path] = set()
    roots = [
        ('会话录包', _get_logs_dir()),
        ('实车录包', WORKSPACE / 'real_car_bag'),
    ]
    for group_label, root in roots:
        if not root.is_dir():
            continue
        # 1. Indexed bags with metadata.yaml
        candidates = sorted(root.rglob('metadata.yaml'), key=lambda p: p.stat().st_mtime, reverse=True)
        for meta_path in candidates:
            bag_dir = meta_path.parent.resolve()
            if bag_dir in seen:
                continue
            seen.add(bag_dir)
            try:
                meta = yaml.safe_load(meta_path.read_text(encoding='utf-8')) or {}
                info = meta.get('rosbag2_bagfile_information') or {}
                topics = set()
                for entry in (info.get('topics_with_message_count') or []):
                    tmeta = entry.get('topic_metadata') if isinstance(entry, dict) else None
                    cnt = int(entry.get('message_count', 0)) if isinstance(entry, dict) else 0
                    if isinstance(tmeta, dict) and tmeta.get('name') and cnt > 0:
                        topics.add(str(tmeta['name']))
                has_cloud = any(t in topics for t in ('/lidar/points', '/livox/lidar', '/lidar_mid360/points'))
                has_imu = any(t in topics for t in ('/livox/imu', '/lidar_mid360/imu'))
                if not (has_cloud and has_imu):
                    continue
                dur_ns = int((info.get('duration') or {}).get('nanoseconds', 0) or 0)
                dur_s = round(dur_ns / 1e9, 1)
                mcap_files = list(bag_dir.glob('*.mcap'))
                size_mb = round(sum(f.stat().st_size for f in mcap_files) / (1024 * 1024), 2)
                rel = str(bag_dir.relative_to(WORKSPACE))
                kind = '仿真录包' if ('/lidar_mid360/imu' in topics and '/livox/imu' not in topics) else '真车录包'
                out.append({
                    'bag_path': rel,
                    'group': group_label,
                    'kind': kind,
                    'duration_s': dur_s,
                    'segments': len(mcap_files),
                    'size_mb': size_mb,
                    'needs_reindex': False,
                    'label': f'[{group_label}·{kind}] {rel}（{dur_s:.0f}s · {len(mcap_files)}片 · {size_mb:.1f} MB）',
                })
                if len(out) >= 40:
                    return out
            except Exception:
                continue

        # 2. Power-cut MCAP bags with sealed *.mcap files but missing metadata.yaml (auto-reindexed on replay)
        mcap_dirs: dict[Path, list[Path]] = {}
        for mf in root.rglob('*.mcap'):
            if mf.is_file() and _is_sealed_mcap(mf):
                bdir = mf.parent.resolve()
                if bdir not in seen:
                    mcap_dirs.setdefault(bdir, []).append(mf)
        for bag_dir, mcap_files in sorted(
            mcap_dirs.items(),
            key=lambda kv: max(f.stat().st_mtime for f in kv[1]),
            reverse=True,
        ):
            seen.add(bag_dir)
            try:
                size_mb = round(sum(f.stat().st_size for f in mcap_files) / (1024 * 1024), 2)
                rel = str(bag_dir.relative_to(WORKSPACE))
                out.append({
                    'bag_path': rel,
                    'group': group_label,
                    'kind': '断电待索引',
                    'duration_s': 0.0,
                    'segments': len(mcap_files),
                    'size_mb': size_mb,
                    'needs_reindex': True,
                    'label': f'[{group_label}·断电恢复] {rel}（{len(mcap_files)}片 · {size_mb:.1f} MB · 回放时自动补索引）',
                })
                if len(out) >= 40:
                    return out
            except Exception:
                continue
    return out


def auto_generate_terrain(map_dir: str) -> dict:
    """One-click auto-generate runnable terrain.bin + editable auto_terrain.surf.npz from scanned map_dir."""
    map_dir = str(map_dir or '').strip()
    if not map_dir:
        raise ValueError('地图目录不能为空')
    mpath = (WORKSPACE / map_dir).resolve()
    if not _is_under_workspace(mpath) or mpath == WORKSPACE or not mpath.is_dir():
        raise ValueError(f'地图目录不存在或非法: {map_dir}')
    map_dir = str(mpath.relative_to(WORKSPACE))
    src_pcd = None
    for fname in ('map_full.pcd', 'prior_low.pcd', 'map.pcd'):
        cand = mpath / fname
        if cand.is_file() and cand.stat().st_size > 100:
            src_pcd = cand
            break
    if src_pcd is None:
        raise ValueError(f'目录 {map_dir} 中未找到 map_full.pcd / prior_low.pcd / map.pcd')

    nav_terrain_src = str(WORKSPACE / 'src' / 'navigation' / 'nav_terrain')
    if nav_terrain_src not in sys.path:
        sys.path.insert(0, nav_terrain_src)
    from nav_terrain.terrain_v2 import build_auto_flat_terrain_from_cloud

    res = build_auto_flat_terrain_from_cloud(src_pcd, mpath)
    return {
        'ok': True,
        'map_dir': str(mpath.relative_to(WORKSPACE)),
        'source_pcd': str(src_pcd.relative_to(WORKSPACE)),
        'terrain_file': str((mpath / 'terrain.bin').relative_to(WORKSPACE)),
        'surf_npz': str((mpath / 'auto_terrain.surf.npz').relative_to(WORKSPACE)),
        'z_floor_m': res['z_floor_m'],
        'flat_cells': res['flat_cells'],
        'obstacle_cells': res['obstacle_cells'],
        'tunnel_cells': res['tunnel_cells'],
        'unknown_cells': res['unknown_cells'],
    }


def list_logs() -> list[dict]:
    if not LOGS_DIR.is_dir():
        return []
    out = []
    for sub in sorted([p for p in LOGS_DIR.iterdir() if p.is_dir()], reverse=True)[:30]:
        size_mb = sum(f.stat().st_size for f in sub.rglob('*') if f.is_file()) / (1024 * 1024)
        bag_dir = sub / 'bag'
        bag_files = list(bag_dir.glob('*.mcap')) if bag_dir.is_dir() else []
        out.append({
            'name': sub.name,
            'size_mb': round(size_mb, 2),
            'has_auto_map': (sub / 'auto_map' / 'prior_low.pcd').is_file(),
            'has_blackbox': (sub / 'flight.jsonl').is_file(),
            'has_bag': bag_dir.is_dir(),
            'bag_segments': len(bag_files),
        })
    return out


def export_diag_zip(seconds: int = 60) -> bytes:
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, 'w', compression=zipfile.ZIP_DEFLATED) as zf:
        for name in CONFIG_FILES:
            p = CONFIG_DIR / f'{name}.yaml'
            if p.is_file():
                zf.write(p, f'config/{p.name}')
        if LOGS_DIR.is_dir():
            sessions = sorted([p for p in LOGS_DIR.iterdir() if p.is_dir()], reverse=True)
            if sessions:
                latest = sessions[0]
                bb = latest / 'flight.jsonl'
                if bb.is_file():
                    lines = bb.read_text(errors='ignore').splitlines()
                    tail = '\n'.join(lines[-max(200, seconds * 25):])
                    zf.writestr(f'logs/{latest.name}/flight_tail.jsonl', tail)
        for rep in REPORTS_DIR.glob('*/summary.json'):
            zf.write(rep, f'reports/{rep.parent.name}/summary.json')
    return buf.getvalue()


class RosV2Bridge:
    """单进程 ROS 2 导航栈实时遥测、指令、自动录包、Gazebo 3D 联动与离线优化桥接器。"""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._loc_status: dict = {'mode': 'OFFLINE', 'detail': '系统未启动', 'pose': {'x': 0, 'y': 0, 'z': 0, 'yaw': 0}}
        self._nav_status: dict = {'nav_state': 'IDLE', 'passage_mode': 'FREE_CRUISE', 'plan_status': '-', 'detail': '系统未启动', 'emergency_locked': False}
        self._chassis_status: dict = {'transport': 'gazebo', 'online': False, 'tx_frames': 0, 'rx_frames': 0, 'bad_crc': 0}
        self._loc_stamp = 0.0
        self._nav_stamp = 0.0
        self._chassis_stamp = 0.0
        self._ros_ok = False
        self._node = None
        self._loc_cmd_pub = None
        self._nav_cmd_pub = None
        self._stack_proc: subprocess.Popen | None = None
        self._sim_proc: subprocess.Popen | None = None
        self._sim_report_proc: subprocess.Popen | None = None
        self._opt_proc: subprocess.Popen | None = None
        self._active_session_dir: Path | None = None
        self._active_replay_bag: Path | None = None
        self._opt_log: list[str] = []
        self._opt_status = '空闲'
        self._opt_output = ''
        self._stack_log: list[str] = []
        self._pub_lock = threading.Lock()
        self._control_locked = False
        self._sim_mode_label = '未运行'
        self._running_sim_arena: str | None = None
        self._bag_recorder_alive = False
        self._shutdown_evt = threading.Event()
        _clean_zombie_fastdds_shm()
        self._start_ros_thread()
        self._start_quota_thread()

    def _protected_log_paths(self) -> set[Path]:
        with self._lock:
            out: set[Path] = set()
            if self._active_session_dir is not None:
                out.add(self._active_session_dir)
            if self._active_replay_bag is not None:
                out.add(self._active_replay_bag)
            return out

    def _start_quota_thread(self) -> None:
        def quota_worker():
            while not self._shutdown_evt.wait(300.0):
                try:
                    enforce_logs_quota(self._protected_log_paths())
                except Exception:
                    pass

        threading.Thread(target=quota_worker, daemon=True).start()

    def _start_ros_thread(self) -> None:
        def runner():
            try:
                _apply_local_dds_env(os.environ)
                import rclpy
                from rclpy.node import Node
                from std_msgs.msg import String
                if not rclpy.ok():
                    rclpy.init()
                node = Node('pnav_web_bridge')
                loc_pub = node.create_publisher(String, '/localization/command_json', 10)
                nav_pub = node.create_publisher(String, '/nav/command_json', 10)
                with self._lock:
                    self._node = node
                    self._loc_cmd_pub = loc_pub
                    self._nav_cmd_pub = nav_pub

                def on_loc(msg):
                    try:
                        data = json.loads(msg.data)
                        with self._lock:
                            self._loc_status = data
                            self._loc_stamp = time.time()
                    except Exception:
                        pass

                def on_nav(msg):
                    try:
                        data = json.loads(msg.data)
                        with self._lock:
                            self._nav_status = data
                            self._nav_stamp = time.time()
                            if 'emergency_locked' in data:
                                self._control_locked = bool(data['emergency_locked'])
                    except Exception:
                        pass

                def on_ch(msg):
                    try:
                        data = json.loads(msg.data)
                        with self._lock:
                            self._chassis_status = data
                            self._chassis_stamp = time.time()
                    except Exception:
                        pass

                def check_bag_node():
                    try:
                        names = node.get_node_names()
                        alive = any('rosbag2_recorder' in n for n in names)
                        with self._lock:
                            self._bag_recorder_alive = alive
                    except Exception:
                        pass

                node.create_subscription(String, '/localization/status_json', on_loc, 10)
                node.create_subscription(String, '/nav/status_json', on_nav, 10)
                node.create_subscription(String, '/chassis/status_json', on_ch, 10)
                node.create_timer(1.0, check_bag_node)
                with self._lock:
                    self._ros_ok = True
                rclpy.spin(node)
            except Exception as exc:
                with self._lock:
                    self._ros_ok = False
                    self._stack_log.append(f'[桥接] ROS 2 桥接未激活: {exc}')

        t = threading.Thread(target=runner, daemon=True)
        t.start()

    def shutdown(self) -> None:
        self._shutdown_evt.set()
        self.stop_optimizer()
        self.stop_stack()
        with self._lock:
            node = self._node
            self._node = None
            self._loc_cmd_pub = None
            self._nav_cmd_pub = None
            self._ros_ok = False
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
        try:
            import rclpy
            rclpy.try_shutdown()
        except Exception:
            pass

    @staticmethod
    def _validate_loc_payload(payload: dict) -> dict:
        if not isinstance(payload, dict):
            raise ValueError('定位控制指令必须是 JSON 对象')
        action = payload.get('action')
        if not isinstance(action, str) or action not in _ALLOWED_LOC_ACTIONS:
            raise ValueError(f'未知定位控制指令 action={action!r}')
        clean: dict = {'action': action}
        if action == 'apply_pose':
            clean['x'] = _strict_finite_float(payload.get('x'), 'x', -1e4, 1e4)
            clean['y'] = _strict_finite_float(payload.get('y'), 'y', -1e4, 1e4)
            if 'yaw' in payload and payload['yaw'] is not None:
                clean['yaw'] = _strict_finite_float(payload.get('yaw'), 'yaw', -100.0, 100.0)
        elif action == 'trigger_match':
            if 'x' in payload and payload['x'] is not None:
                clean['x'] = _strict_finite_float(payload.get('x'), 'x', -1e4, 1e4)
            if 'y' in payload and payload['y'] is not None:
                clean['y'] = _strict_finite_float(payload.get('y'), 'y', -1e4, 1e4)
            if 'yaw' in payload and payload['yaw'] is not None:
                clean['yaw'] = _strict_finite_float(payload.get('yaw'), 'yaw', -100.0, 100.0)
            if 'auto_apply' in payload:
                clean['auto_apply'] = strict_bool(payload['auto_apply'], name='auto_apply')
        elif action == 'set_switches':
            for bk in ('use_prior_terrain_map', 'match_on_startup', 'continuous_match_correction', 'reset_origin'):
                if bk in payload:
                    clean[bk] = strict_bool(payload[bk], name=bk)
            for fk in ('match_z_min_m', 'match_z_max_m'):
                if fk in payload and payload[fk] is not None:
                    clean[fk] = _strict_finite_float(payload[fk], fk, -5.0, 10.0)
        elif action == 'set_quick_params':
            for fk in ('match_z_min_m', 'match_z_max_m'):
                if fk in payload and payload[fk] is not None:
                    clean[fk] = _strict_finite_float(payload[fk], fk, -5.0, 10.0)
        return clean

    @staticmethod
    def _validate_nav_payload(payload: dict) -> dict:
        if not isinstance(payload, dict):
            raise ValueError('导航控制指令必须是 JSON 对象')
        action = payload.get('action')
        if not isinstance(action, str) or action not in _ALLOWED_NAV_ACTIONS:
            raise ValueError(f'未知导航控制指令 action={action!r}')
        clean: dict = {'action': action}
        if action == 'set_goal':
            clean['x'] = _strict_finite_float(payload.get('x'), 'x', -1e4, 1e4)
            clean['y'] = _strict_finite_float(payload.get('y'), 'y', -1e4, 1e4)
        elif action == 'set_lock':
            clean['locked'] = strict_bool(payload.get('locked'), name='locked')
        elif action in ('set_use_prior', 'set_free_prior_clear'):
            for bk in ('use_prior_terrain_map', 'allow_free_prior_ray_clear'):
                if bk in payload:
                    clean[bk] = strict_bool(payload[bk], name=bk)
        elif action in ('set_quick_params', 'set_obs_z_max', 'set_max_vel'):
            for fk in ('obs_z_max_m', 'normal_obs_z_max_m', 'max_vel_xy_mps'):
                if fk in payload and payload[fk] is not None:
                    clean[fk] = _strict_finite_float(payload[fk], fk, 0.05, 10.0)
        return clean

    def publish_loc_cmd(self, payload: dict) -> dict:
        clean = self._validate_loc_payload(payload)
        with self._pub_lock:
            with self._lock:
                pub = self._loc_cmd_pub
            if pub is not None:
                from std_msgs.msg import String
                m = String()
                m.data = json.dumps(clean)
                pub.publish(m)
                return {'ok': True, 'sent': clean}
        return {'ok': False, 'error': 'ROS 2 桥接未连接'}

    def publish_nav_cmd(self, payload: dict) -> dict:
        clean = self._validate_nav_payload(payload)
        with self._pub_lock:
            with self._lock:
                if clean['action'] == 'set_lock':
                    self._control_locked = clean['locked']
                pub = self._nav_cmd_pub
            if pub is not None:
                from std_msgs.msg import String
                m = String()
                m.data = json.dumps(clean)
                pub.publish(m)
                return {'ok': True, 'sent': clean}
        if clean['action'] == 'set_lock':
            return {'ok': True, 'local_only': True, 'sent': clean}
        return {'ok': False, 'local_only': True, 'error': 'ROS 2 桥接未连接', 'sent': clean}

    def apply_switches(self, updates: dict, reset_origin: bool = False) -> dict:
        cur = set_nav_switches(updates)
        loc_cmd = {
            'action': 'set_switches',
            'use_prior_terrain_map': cur['use_prior_terrain_map'],
            'match_on_startup': cur['match_on_startup'],
            'continuous_match_correction': cur['continuous_match_correction'],
        }
        if reset_origin:
            loc_cmd['reset_origin'] = True
        self.publish_loc_cmd(loc_cmd)
        self.publish_nav_cmd({
            'action': 'set_use_prior',
            'use_prior_terrain_map': cur['use_prior_terrain_map'],
            'allow_free_prior_ray_clear': cur['allow_free_prior_ray_clear'],
        })
        mapping_mode = not (
            cur['use_prior_terrain_map'] or cur['match_on_startup'] or cur['continuous_match_correction']
        )
        return {'ok': True, 'switches': cur, 'mapping_mode': mapping_mode}

    def reload_running_map(self) -> dict:
        """Hot-reload prior_low.pcd, terrain.bin & spawn_pose_self into live LocalizerNode & NavNode."""
        r_loc = self.publish_loc_cmd({'action': 'reload_map'})
        r_nav = self.publish_nav_cmd({'action': 'reload_map'})
        return {'ok': True, 'loc': r_loc, 'nav': r_nav}

    def apply_quick_params(self, updates: dict) -> dict:
        cur = set_quick_params(updates)
        nav_payload: dict = {'action': 'set_quick_params'}
        if 'obs_z_max_m' in updates and updates['obs_z_max_m'] is not None:
            nav_payload['obs_z_max_m'] = cur['obs_z_max_m']
        if 'max_vel_xy_mps' in updates and updates['max_vel_xy_mps'] is not None:
            nav_payload['max_vel_xy_mps'] = cur['max_vel_xy_mps']
        if len(nav_payload) > 1:
            self.publish_nav_cmd(nav_payload)
        if 'match_z_max_m' in updates and updates['match_z_max_m'] is not None:
            self.publish_loc_cmd({'action': 'set_quick_params', 'match_z_max_m': cur['match_z_max_m']})
        return {'ok': True, 'quick_params': cur}

    def apply_scene_preset(self, preset: str, map_dir: str = '') -> dict:
        key = str(preset or '').strip().lower()
        need_restart_map = False
        sim_arena_target: str | None = None
        if key == 'rmul_race':
            rmul_dir = 'maps/rmul/RMUL2027_3V3_V1.0.0_terrain'
            if (WORKSPACE / rmul_dir / 'terrain.bin').is_file():
                select_active_map(rmul_dir)
                need_restart_map = True
            self.apply_switches({
                'use_prior_terrain_map': True,
                'match_on_startup': True,
                'continuous_match_correction': True,
                'allow_free_prior_ray_clear': False,
            })
            self.apply_quick_params({'obs_z_max_m': 0.21, 'match_z_max_m': 0.50, 'max_vel_xy_mps': 2.20})
            sim_arena_target = 'rmul'
            title = 'RMUL 3v3 竞赛预设（障碍≤0.21m · 匹配≤0.50m · 2.2m/s）'
        elif key == 'rmuc_race':
            rmuc_dir = 'maps/rmuc/RMUC2027_V1.0.0_terrain'
            if (WORKSPACE / rmuc_dir / 'terrain.bin').is_file():
                select_active_map(rmuc_dir)
                need_restart_map = True
            self.apply_switches({
                'use_prior_terrain_map': True,
                'match_on_startup': True,
                'continuous_match_correction': True,
                'allow_free_prior_ray_clear': False,
            })
            self.apply_quick_params({'obs_z_max_m': 0.21, 'match_z_max_m': 1.00, 'max_vel_xy_mps': 2.20})
            sim_arena_target = 'rmuc'
            title = 'RMUC 7v7 竞赛预设（障碍≤0.21m · 匹配≤1.00m · 2.2m/s）'
        elif key == 'custom_map_test':
            target_dir = str(map_dir or '').strip()
            if target_dir and (WORKSPACE / target_dir / 'terrain.bin').is_file():
                select_active_map(target_dir)
                need_restart_map = True
            self.apply_switches({
                'use_prior_terrain_map': True,
                'match_on_startup': True,
                'continuous_match_correction': True,
                'allow_free_prior_ray_clear': True,
            })
            self.apply_quick_params({'obs_z_max_m': 0.45, 'match_z_max_m': 0.80, 'max_vel_xy_mps': 2.00})
            sim_arena_target = 'custom_room'
            title = '自建场地实测预设（实体先验射线可清 · 障碍≤0.45m · 匹配≤0.80m · 限速2.0m/s）'
        elif key == 'no_prior_test':
            _patch_navigation_yaml({'spawn_pose_self': '[0.00, 0.00, 0.0000]'})
            self.apply_switches({
                'use_prior_terrain_map': False,
                'match_on_startup': False,
                'continuous_match_correction': False,
                'allow_free_prior_ray_clear': False,
            }, reset_origin=True)
            self.apply_quick_params({'obs_z_max_m': 0.45, 'match_z_max_m': 0.80, 'max_vel_xy_mps': 2.00})
            sim_arena_target = 'custom_room'
            title = '无先验直跑 / 纯建图预设（已归零原点与体素 · 障碍≤0.45m · 限速2.0m/s）'
        else:
            raise ValueError(f'未知场景预设: {preset}')

        if need_restart_map:
            self.reload_running_map()
        if sim_arena_target:
            set_sim_arena(sim_arena_target)
        return {
            'ok': True,
            'preset': key,
            'title': title,
            'reloaded_live': need_restart_map,
            'need_restart_map': False,
            'arena': get_nav_arena(),
            'switches': get_nav_switches(),
            'quick_params': get_quick_params(),
            'sim_arena': get_sim_arena(),
        }

    def save_current_map(self, name: str = '', source_session: str = '') -> dict:
        import re
        raw_name = str(name or '').strip()
        if raw_name:
            if any(ch in raw_name for ch in ('/', '\\', '\x00')) or '..' in raw_name or any(ord(ch) < 32 for ch in raw_name):
                raise ValueError('地图名称不能包含路径分隔符（/、\\）、.. 或控制字符')
            clean_name = re.sub(r'[^\w\-.]', '_', raw_name, flags=re.UNICODE).strip('._')
            if not clean_name:
                raise ValueError('地图名称无效，请使用中文、英文、数字、下划线或短横线')
            if len(clean_name) > 80:
                raise ValueError('地图名称过长（最多 80 个字符）')
        else:
            clean_name = datetime.now().strftime('scan_%Y%m%d_%H%M%S')
        custom_root = (MAPS_DIR / 'custom').resolve()
        custom_root.mkdir(parents=True, exist_ok=True)
        dst_dir = (custom_root / clean_name).resolve()
        if not _is_under_workspace(dst_dir) or dst_dir.parent != custom_root:
            raise ValueError(f'非法地图保存名称: {name}')

        src_pcd: Path | None = None
        src_full_pcd: Path | None = None
        src_session_clean = str(source_session or '').strip()
        if src_session_clean:
            cand = (LOGS_DIR / src_session_clean / 'auto_map' / 'prior_low.pcd').resolve()
            cand_full = (LOGS_DIR / src_session_clean / 'auto_map' / 'map_full.pcd').resolve()
            if not _is_under_workspace(cand) or not cand.is_file():
                if _is_under_workspace(cand_full) and cand_full.is_file():
                    src_full_pcd = cand_full
                    src_pcd = cand_full
                else:
                    raise ValueError(f'指定会话中未找到自动建图文件: {src_session_clean}')
            else:
                src_pcd = cand
                if _is_under_workspace(cand_full) and cand_full.is_file():
                    src_full_pcd = cand_full
        else:
            # Flush live AutoMappers first so latest low-band & full-3D voxels are persisted atomically before copying
            with self._lock:
                prev_flushes = int(self._loc_status.get('auto_map_flushes', 0) or 0)
                live_path = str(self._loc_status.get('auto_map_path', '') or '')
                live_full_path = str(self._loc_status.get('auto_map_full_path', '') or '')
            if self._loc_cmd_pub is not None:
                self.publish_loc_cmd({'action': 'flush_auto_map'})
                deadline = time.time() + 1.0
                while time.time() < deadline:
                    with self._lock:
                        if int(self._loc_status.get('auto_map_flushes', 0) or 0) > prev_flushes:
                            live_path = str(self._loc_status.get('auto_map_path', '') or live_path)
                            live_full_path = str(self._loc_status.get('auto_map_full_path', '') or live_full_path)
                            break
                    time.sleep(0.05)
            if live_path:
                lp = Path(live_path)
                if not lp.is_absolute():
                    lp = (WORKSPACE / lp).resolve()
                if lp.is_file():
                    src_pcd = lp
            if live_full_path:
                fp = Path(live_full_path)
                if not fp.is_absolute():
                    fp = (WORKSPACE / fp).resolve()
                if fp.is_file():
                    src_full_pcd = fp
            if src_pcd is None and LOGS_DIR.is_dir():
                for sub in sorted([d for d in LOGS_DIR.iterdir() if d.is_dir()], reverse=True):
                    cand = sub / 'auto_map' / 'prior_low.pcd'
                    cand_full = sub / 'auto_map' / 'map_full.pcd'
                    if cand.is_file() and cand.stat().st_size > 100:
                        src_pcd = cand
                        if cand_full.is_file() and cand_full.stat().st_size > 100:
                            src_full_pcd = cand_full
                        break
                    if cand_full.is_file() and cand_full.stat().st_size > 100:
                        src_pcd = cand_full
                        src_full_pcd = cand_full
                        break
        if src_pcd is None or not src_pcd.is_file():
            raise ValueError('当前尚未生成可保存的建图点云（请先启动系统并移动雷达采集数据）')

        dst_dir.mkdir(parents=True, exist_ok=True)
        dst_prior = dst_dir / 'prior_low.pcd'
        _copy_file_atomic(src_pcd, dst_prior)
        dst_full_rel = ''
        full_pts_count = 0
        if src_full_pcd is not None and src_full_pcd.is_file():
            dst_full = dst_dir / 'map_full.pcd'
            _copy_file_atomic(src_full_pcd, dst_full)
            dst_full_rel = str(dst_full.relative_to(WORKSPACE))

        pts_count = 0
        try:
            nav_terrain_src = str(WORKSPACE / 'src' / 'navigation' / 'nav_terrain')
            if nav_terrain_src not in sys.path:
                sys.path.insert(0, nav_terrain_src)
            from nav_terrain.point_cloud import read_pcd
            pts_count = int(len(read_pcd(dst_prior)))
            if dst_full_rel:
                full_pts_count = int(len(read_pcd(dst_dir / 'map_full.pcd')))
        except Exception:
            pass
        return {
            'ok': True,
            'map_dir': str(dst_dir.relative_to(WORKSPACE)),
            'pcd_path': str(dst_prior.relative_to(WORKSPACE)),
            'full_pcd_path': dst_full_rel,
            'has_full_pcd': bool(dst_full_rel),
            'source': str(src_pcd.relative_to(WORKSPACE)) if _is_under_workspace(src_pcd) else str(src_pcd),
            'points': pts_count,
            'full_points': full_pts_count,
            'size_kb': round(dst_prior.stat().st_size / 1024.0, 1),
        }

    def quick_launch(
        self,
        env_mode: str = 'real',
        venue: str = 'custom',
        intent: str = 'match',
        map_dir: str = '',
        start: bool = True,
        gui: bool = True,
    ) -> dict:
        """Unified one-click setup & launch: (real|gazebo) x (rmul|rmuc|custom) x (match|mapping|direct)."""
        env_norm = 'real' if str(env_mode or '').strip().lower() == 'real' else 'gazebo'
        venue_norm = str(venue or 'custom').strip().lower()
        if venue_norm not in ('rmul', 'rmuc', 'custom'):
            raise ValueError(f'未知场地类型: {venue}（仅支持 rmul / rmuc / custom）')
        intent_norm = str(intent or 'match').strip().lower()
        if intent_norm not in ('match', 'mapping', 'direct'):
            raise ValueError(f'未知运行方式: {intent}（仅支持 match / mapping / direct）')

        sim_arena_map = {'rmul': 'rmul', 'rmuc': 'rmuc', 'custom': 'custom_room'}
        target_sim_arena = sim_arena_map[venue_norm]
        set_sim_arena(target_sim_arena)

        # Venue-specific sensible defaults
        if venue_norm == 'rmul':
            qp_defaults = {'obs_z_max_m': 0.21, 'match_z_max_m': 0.50, 'max_vel_xy_mps': 2.20}
        elif venue_norm == 'rmuc':
            qp_defaults = {'obs_z_max_m': 0.21, 'match_z_max_m': 1.00, 'max_vel_xy_mps': 2.20}
        else:
            qp_defaults = {'obs_z_max_m': 0.45, 'match_z_max_m': 0.80, 'max_vel_xy_mps': 2.00}

        reloaded_map = False
        chosen_map_dir = str(map_dir or '').strip()

        if intent_norm == 'match':
            # Auto-resolve map if caller didn't pick one explicitly
            if not chosen_map_dir:
                cat = list_selectable_maps()['maps']
                matched = [m for m in cat if m.get('has_terrain') and m.get('venue') == venue_norm]
                if not matched and venue_norm == 'custom':
                    matched = [m for m in cat if m.get('has_terrain')]
                if matched:
                    chosen_map_dir = matched[0]['map_dir']
            if not chosen_map_dir:
                if venue_norm in ('rmul', 'rmuc'):
                    v_label = '3V3 (RMUL)' if venue_norm == 'rmul' else '7V7 (RMUC)'
                    raise ValueError(f'本地未找到 {v_label} 官方地图，请在下拉框手动选择一幅已有地图，或改用「自定义空间 / 自己建图 / 不建图直接运行」')
                raise ValueError('当前没有可匹配的已导出地图，请先选择「自己建图」或「不建图直跑」')
            # Auto-generate terrain if user picked a scanned map that has PCD but not yet terrain.bin
            mpath = (WORKSPACE / chosen_map_dir).resolve()
            if _is_under_workspace(mpath) and mpath.is_dir():
                has_tbin = any((mpath / rel).is_file() for rel in ('terrain.bin', 'terrain/terrain.bin', 'terrain_web/terrain.bin'))
                if not has_tbin and any((mpath / f).is_file() for f in ('map_full.pcd', 'prior_low.pcd', 'map.pcd')):
                    auto_generate_terrain(chosen_map_dir)
            select_active_map(chosen_map_dir)
            reloaded_map = True
            self.apply_switches({
                'use_prior_terrain_map': True,
                'match_on_startup': True,
                'continuous_match_correction': True,
                'allow_free_prior_ray_clear': (venue_norm == 'custom'),
            })
        else:
            # mapping or direct (no prior map)
            _patch_navigation_yaml({'spawn_pose_self': '[0.00, 0.00, 0.0000]'})
            self.apply_switches({
                'use_prior_terrain_map': False,
                'match_on_startup': False,
                'continuous_match_correction': False,
                'allow_free_prior_ray_clear': False,
            }, reset_origin=(intent_norm == 'mapping'))

        self.apply_quick_params(qp_defaults)

        start_res = None
        if start:
            with self._lock:
                running = self._stack_proc is not None and self._stack_proc.poll() is None
                cur_label = self._sim_mode_label
                cur_sim_arena = self._running_sim_arena
            cur_is_real = ('真车' in cur_label) if running else False
            need_restart = running and (
                (env_norm == 'real') != cur_is_real or
                (env_norm == 'gazebo' and cur_sim_arena != target_sim_arena)
            )
            if need_restart:
                self.stop_stack()
                running = False
            if not running:
                start_res = self.start_stack(
                    mode=env_norm,
                    gui=gui,
                    arena=(target_sim_arena if env_norm == 'gazebo' else None),
                )
            elif reloaded_map:
                self.reload_running_map()
        elif reloaded_map:
            self.reload_running_map()

        env_zh = '真车' if env_norm == 'real' else 'Gazebo 仿真'
        venue_zh = {'rmul': '3V3 场地', 'rmuc': '7V7 场地', 'custom': '自定义空间'}[venue_norm]
        intent_zh = {'match': '匹配已有地图', 'mapping': '自己建图', 'direct': '不建图直跑'}[intent_norm]
        summary = f'{env_zh} · {venue_zh} · {intent_zh}'
        if intent_norm == 'match' and chosen_map_dir:
            summary += f'（{Path(chosen_map_dir).name}）'
        return {
            'ok': True,
            'summary': summary,
            'env': env_norm,
            'venue': venue_norm,
            'intent': intent_norm,
            'arena': get_nav_arena(),
            'switches': get_nav_switches(),
            'quick_params': get_quick_params(),
            'sim_arena': get_sim_arena(),
            'started': bool(start_res is not None),
            'start_result': start_res,
        }

    def start_stack(self, mode: str = 'gazebo', gui: bool = True, arena: str | None = None) -> dict:
        ensure_configs()
        logs_root = _get_logs_dir()
        session_name = datetime.now().strftime('%Y%m%d_%H%M%S')
        session_dir_path = logs_root / session_name
        # Run log pruning & zombie FastDDS SHM cleanup OUTSIDE self._lock so /api/v2/state never stalls!
        enforce_logs_quota(self._protected_log_paths() | {session_dir_path})
        _clean_zombie_fastdds_shm()
        with self._lock:
            if self._stack_proc and self._stack_proc.poll() is None:
                return {'ok': True, 'message': '导航栈已在运行中'}
            session_dir = str(session_dir_path)
            self._active_session_dir = session_dir_path
            self._active_replay_bag = None
            nav_arena = get_nav_arena()
            _ensure_prior_pcd(WORKSPACE / nav_arena['prior_map_dir'])

            env = _apply_local_dds_env(os.environ.copy())
            is_gazebo = (mode != 'real')
            locked = False
            self._control_locked = False
            auto_rec = get_auto_record()
            if is_gazebo:
                if arena is not None and str(arena).strip():
                    sim_arena = set_sim_arena(str(arena))['sim_arena']
                else:
                    sim_arena = get_sim_arena()
                self._running_sim_arena = sim_arena
                arena_zh = {'rmul': 'RMUL 3v3', 'rmuc': 'RMUC 7v7', 'custom_room': '陌生房间 10×8m'}.get(sim_arena, sim_arena.upper())
                self._sim_mode_label = f'Gazebo 3D 物理仿真（{arena_zh}）'
            else:
                sim_arena = None
                self._running_sim_arena = None
                self._sim_mode_label = '真车实机模式（含 MID-360 驱动）'

            cmd = [
                'ros2', 'launch', 'nav_bringup', 'navigation.launch.py',
                f'mode:={"gazebo" if is_gazebo else "real"}',
                f'launch_gazebo:={"true" if is_gazebo else "false"}',
                f'gui:={"true" if gui else "false"}',
                f'session_dir:={session_dir}',
                f'default_control_locked:={"true" if locked else "false"}',
                f'auto_record:={"true" if auto_rec else "false"}',
            ]
            if is_gazebo and sim_arena:
                cmd.append(f'arena:={sim_arena}')
            self._stack_proc = subprocess.Popen(
                cmd, cwd=str(WORKSPACE), env=env,
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                preexec_fn=os.setsid,
            )
            self._stack_log = [f'[启动 {self._sim_mode_label}] {" ".join(cmd)}']

            def drain(proc):
                assert proc.stdout is not None
                try:
                    for line in proc.stdout:
                        with self._lock:
                            self._stack_log.append(line.rstrip())
                            if len(self._stack_log) > 300:
                                self._stack_log = self._stack_log[-300:]
                finally:
                    try:
                        proc.stdout.close()
                    except Exception:
                        pass
                    proc.wait()

            threading.Thread(target=drain, args=(self._stack_proc,), daemon=True).start()
            return {
                'ok': True,
                'session_dir': session_dir,
                'auto_record': auto_rec,
                'mode': self._sim_mode_label,
                'sim_arena': sim_arena,
            }

    def start_replay(self, bag_path: str, rate: float = 1.0, loop: bool = False) -> dict:
        raw = str(bag_path or '').strip()
        if not raw:
            raise ValueError('请选择要回放的 MCAP 录包目录')
        bpath = (WORKSPACE / raw).resolve()
        if not _is_under_workspace(bpath) or not bpath.exists():
            raise ValueError(f'录包目录不存在或越界: {raw}')
        if (bpath / 'bag' / 'metadata.yaml').is_file() or (
            (bpath / 'bag').is_dir() and any((bpath / 'bag').glob('*.mcap'))
        ):
            bpath = bpath / 'bag'
        if not (bpath / 'metadata.yaml').is_file():
            if not ensure_bag_metadata(bpath):
                raise ValueError(f'目录下未找到有效的 ROS 2 bag metadata.yaml 或 .mcap 文件: {raw}')
        rate_val = max(0.1, min(5.0, _strict_finite_float(rate, '回放倍率', 0.01, 20.0)))
        ensure_configs()
        logs_root = _get_logs_dir()
        session_name = datetime.now().strftime('replay_%Y%m%d_%H%M%S')
        session_dir_path = logs_root / session_name
        enforce_logs_quota(self._protected_log_paths() | {session_dir_path, bpath})
        _clean_zombie_fastdds_shm()
        with self._lock:
            if self._stack_proc and self._stack_proc.poll() is None:
                raise ValueError('导航栈正在运行中，请先点击「停止系统」后再启动录包回放')
            session_dir = str(session_dir_path)
            self._active_session_dir = session_dir_path
            self._active_replay_bag = bpath
            env = _apply_local_dds_env(os.environ.copy())
            self._control_locked = False
            self._running_sim_arena = None
            label_name = bpath.parent.name if bpath.name == 'bag' else bpath.name
            self._sim_mode_label = f'录包离线回放（{label_name} · {rate_val:.1f}x）'
            cmd = [
                'ros2', 'launch', 'nav_bringup', 'navigation.launch.py',
                'mode:=replay',
                f'bag:={bpath}',
                f'replay_rate:={rate_val:.2f}',
                f'replay_loop:={"true" if loop else "false"}',
                f'session_dir:={session_dir}',
                'auto_record:=false',
                'default_control_locked:=false',
            ]
            self._stack_proc = subprocess.Popen(
                cmd, cwd=str(WORKSPACE), env=env,
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                preexec_fn=os.setsid,
            )
            self._stack_log = [f'[启动 {self._sim_mode_label}] {" ".join(cmd)}']

            def drain_rep(proc):
                assert proc.stdout is not None
                try:
                    for line in proc.stdout:
                        with self._lock:
                            self._stack_log.append(line.rstrip())
                            if len(self._stack_log) > 300:
                                self._stack_log = self._stack_log[-300:]
                finally:
                    try:
                        proc.stdout.close()
                    except Exception:
                        pass
                    proc.wait()

            threading.Thread(target=drain_rep, args=(self._stack_proc,), daemon=True).start()
            return {
                'ok': True,
                'mode': self._sim_mode_label,
                'bag_path': str(bpath.relative_to(WORKSPACE)),
                'rate': rate_val,
            }

    @staticmethod
    def _kill_proc_unlocked(proc: subprocess.Popen | None) -> None:
        """Gracefully escalate SIGINT -> SIGTERM -> SIGKILL across process group without holding lock."""
        if proc is None:
            return
        pgid = proc.pid
        if proc.poll() is None:
            try:
                os.killpg(pgid, signal.SIGINT)
            except ProcessLookupError:
                pass
            except Exception:
                proc.terminate()
            try:
                proc.wait(timeout=8.0)
                return
            except subprocess.TimeoutExpired:
                pass
            try:
                os.killpg(pgid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            except Exception:
                proc.terminate()
            try:
                proc.wait(timeout=3.0)
                return
            except subprocess.TimeoutExpired:
                pass
            try:
                os.killpg(pgid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            except Exception:
                proc.kill()
            try:
                proc.wait(timeout=2.0)
            except Exception:
                pass
        else:
            # Leader exited, still clean up any surviving children in the same session group.
            try:
                os.killpg(pgid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            except Exception:
                pass

    def stop_stack(self) -> dict:
        with self._lock:
            proc = self._stack_proc
            self._stack_proc = None
            sim_proc = self._sim_proc
            self._sim_proc = None
            rep_proc = self._sim_report_proc
            self._sim_report_proc = None
            self._active_session_dir = None
            self._active_replay_bag = None
            self._sim_mode_label = '未运行'
            self._running_sim_arena = None
        self._kill_proc_unlocked(proc)
        self._kill_proc_unlocked(sim_proc)
        self._kill_proc_unlocked(rep_proc)
        return {'ok': True, 'message': '导航栈与 Gazebo 进程已安全停止' if proc else '当前没有由页面启动的导航进程'}

    def start_optimizer(self, payload: dict) -> dict:
        with self._lock:
            if self._opt_proc and self._opt_proc.poll() is None:
                raise ValueError('离线地图优化任务正在运行中，请等待完成或先取消')
            src_raw = str(payload.get('source', '')).strip()
            out_raw = str(payload.get('output', '')).strip()
            if not src_raw or not out_raw:
                raise ValueError('请填写输入地图目录与输出地图目录')
            src = (WORKSPACE / src_raw).resolve()
            out = (WORKSPACE / out_raw).resolve()
            if not _is_under_workspace(src) or not src.exists():
                raise ValueError(f'输入地图目录不存在: {src_raw}')
            if not (src / 'keyframes.txt').is_file():
                raise ValueError('离线地图优化需要包含 keyframes.txt 与 clouds/ 的关键帧地图目录（单文件 prior_low.pcd 可直接用于「地形标注」或「180° 对称拼接」）')
            maps_root = MAPS_DIR.resolve()
            if not out.is_relative_to(maps_root) or out == maps_root:
                raise ValueError('输出目录必须位于工作区 maps/ 子目录下')
            if out == src or out.is_relative_to(src) or src.is_relative_to(out):
                raise ValueError('输出目录不能与输入目录重叠')
            threads = max(1, min(32, int(payload.get('threads', 4))))
            cmd = ['bash', 'tools/optimize_map.sh', '--in', str(src), '--out', str(out), '--overwrite', '--threads', str(threads)]
            if not bool(payload.get('mls', True)):
                cmd.append('--no-mls')
            if not bool(payload.get('raycasting', False)):
                cmd.append('--no-raycasting')
            else:
                ox = float(payload.get('origin_x', 0.0))
                oy = float(payload.get('origin_y', 0.0))
                oz = float(payload.get('origin_z', 0.0))
                cmd.extend(['--lidar-origin', str(ox), str(oy), str(oz)])

            env = _apply_local_dds_env(os.environ.copy())
            self._opt_status = '运行中'
            self._opt_output = out_raw
            self._opt_log = [f'[启动优化] {" ".join(cmd)}']
            self._opt_proc = subprocess.Popen(
                cmd, cwd=str(WORKSPACE), env=env,
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                preexec_fn=os.setsid,
            )

            def drain_opt(proc):
                assert proc.stdout is not None
                for line in proc.stdout:
                    with self._lock:
                        self._opt_log.append(line.rstrip())
                        if len(self._opt_log) > 300:
                            self._opt_log = self._opt_log[-300:]
                rc = proc.wait()
                with self._lock:
                    self._opt_status = '已完成' if rc == 0 else f'异常退出（代码 {rc}）'

            threading.Thread(target=drain_opt, args=(self._opt_proc,), daemon=True).start()
            return {'ok': True, 'output': out_raw}

    def stop_optimizer(self) -> dict:
        with self._lock:
            proc = self._opt_proc
            self._opt_proc = None
            if proc:
                self._opt_status = '已取消'
                self._opt_log.append('[提示] 用户取消了离线地图优化任务')
        self._kill_proc_unlocked(proc)
        return {'ok': True, 'message': '已取消离线优化任务' if proc else '当前没有运行中的优化任务'}

    def run_light_sim_suite(self) -> dict:
        with self._lock:
            if self._sim_proc and self._sim_proc.poll() is None:
                return {'ok': True, 'running': True, 'message': '闭环回归测试正在运行中'}
            arena = get_nav_arena()
            tbin = arena['terrain_file']
            tpath = (WORKSPACE / tbin).resolve()
            if not _is_under_workspace(tpath):
                raise ValueError(f'地形文件路径越界: {tbin}')
            _validate_terrain_bin(tpath)

            sim_runner = (WORKSPACE / 'install' / 'sentry_nav_core' / 'lib' / 'sentry_nav_core' / 'sentry_sim_runner').resolve()
            if not sim_runner.is_file():
                raise ValueError('找不到 sentry_sim_runner，请先执行 bash cli.sh build')
            out_dir = (WORKSPACE / 'tests' / 'reports' / 'phase2_sim').resolve()
            report_script = (WORKSPACE / 'tests' / 'scenarios' / 'generate_visual_report.py').resolve()

            env = _apply_local_dds_env(os.environ.copy())
            lib_dirs = ['/opt/ros/jazzy/lib']
            install_dir = WORKSPACE / 'install'
            if install_dir.is_dir():
                for pkg_lib in sorted(install_dir.glob('*/lib')):
                    if pkg_lib.is_dir():
                        lib_dirs.append(str(pkg_lib))
            prev_ld = env.get('LD_LIBRARY_PATH', '')
            env['LD_LIBRARY_PATH'] = ':'.join(lib_dirs + ([prev_ld] if prev_ld else []))

            self._sim_proc = subprocess.Popen(
                [str(sim_runner), str(tpath), str(out_dir)],
                cwd=str(WORKSPACE), env=env,
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                preexec_fn=os.setsid,
            )

            def drain_sim(proc):
                assert proc.stdout is not None
                try:
                    for line in proc.stdout:
                        with self._lock:
                            self._stack_log.append('[回归] ' + line.rstrip())
                            if len(self._stack_log) > 300:
                                self._stack_log = self._stack_log[-300:]
                finally:
                    try:
                        proc.stdout.close()
                    except Exception:
                        pass
                    rc = proc.wait()
                if rc == 0 and report_script.is_file():
                    rep = subprocess.Popen(
                        [sys.executable, str(report_script), str(out_dir), str(tpath)],
                        cwd=str(WORKSPACE), env=env,
                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                        preexec_fn=os.setsid,
                    )
                    with self._lock:
                        self._sim_report_proc = rep
                    assert rep.stdout is not None
                    try:
                        for line in rep.stdout:
                            with self._lock:
                                self._stack_log.append('[报告] ' + line.rstrip())
                                if len(self._stack_log) > 300:
                                    self._stack_log = self._stack_log[-300:]
                    finally:
                        try:
                            rep.stdout.close()
                        except Exception:
                            pass
                        rep.wait()
                        with self._lock:
                            if self._sim_report_proc is rep:
                                self._sim_report_proc = None

            threading.Thread(target=drain_sim, args=(self._sim_proc,), daemon=True).start()
        return {'ok': True, 'started': True}

    def state_snapshot(self) -> dict:
        now = time.time()
        auto_rec = get_auto_record()
        sim_arena = get_sim_arena()
        arena = get_nav_arena()
        cfg_switches = get_nav_switches()
        cfg_quick = get_quick_params()
        with self._lock:
            stack_running = self._stack_proc is not None and self._stack_proc.poll() is None
            sim_running = (
                (self._sim_proc is not None and self._sim_proc.poll() is None)
                or (self._sim_report_proc is not None and self._sim_report_proc.poll() is None)
            )
            opt_running = self._opt_proc is not None and self._opt_proc.poll() is None
            loc_fresh = (now - self._loc_stamp) < 2.5
            nav_fresh = (now - self._nav_stamp) < 2.5
            ch_fresh = (now - self._chassis_stamp) < 2.5
            loc_mode = str(self._loc_status.get('mode', ''))
            has_odom = bool(self._loc_status.get('has_odom', False))
            sensor_age = float(self._loc_status.get('sensor_age_s', 99.0))
            live_stack = stack_running or loc_fresh or nav_fresh
            eff_switches = dict(cfg_switches)
            if loc_fresh and isinstance(self._loc_status.get('switches'), dict):
                eff_switches.update(self._loc_status['switches'])
            if nav_fresh and 'allow_free_prior_ray_clear' in self._nav_status:
                eff_switches['allow_free_prior_ray_clear'] = bool(self._nav_status['allow_free_prior_ray_clear'])
            eff_quick = {
                'obs_z_max_m': (
                    round(float(self._nav_status['obs_z_max_m']), 3)
                    if (nav_fresh and 'obs_z_max_m' in self._nav_status)
                    else cfg_quick['obs_z_max_m']
                ),
                'match_z_max_m': (
                    round(float(self._loc_status['match_z_max_m']), 3)
                    if (loc_fresh and 'match_z_max_m' in self._loc_status)
                    else cfg_quick['match_z_max_m']
                ),
                'max_vel_xy_mps': (
                    round(float(self._nav_status['max_vel_xy_mps']), 2)
                    if (nav_fresh and 'max_vel_xy_mps' in self._nav_status)
                    else cfg_quick['max_vel_xy_mps']
                ),
            }
            mapping_mode = not (
                bool(eff_switches.get('use_prior_terrain_map', True))
                or bool(eff_switches.get('match_on_startup', True))
                or bool(eff_switches.get('continuous_match_correction', True))
            )
            loaded_terrain_path = str(self._nav_status.get('loaded_terrain_path', '') or '') if nav_fresh else ''
            cfg_terrain_abs = str((WORKSPACE / arena['terrain_file']).resolve()) if arena.get('terrain_file') else ''
            map_sync_mismatch = False
            if (live_stack and nav_fresh and bool(eff_switches.get('use_prior_terrain_map', True)) and
                    loaded_terrain_path and cfg_terrain_abs):
                try:
                    map_sync_mismatch = (Path(loaded_terrain_path).resolve() != Path(cfg_terrain_abs).resolve())
                except Exception:
                    map_sync_mismatch = (loaded_terrain_path != cfg_terrain_abs)
            return {
                'timestamp': now,
                'ros_bridge_ok': self._ros_ok,
                'stack_running': live_stack,
                'map_sync_mismatch': map_sync_mismatch,
                'loaded_terrain_path': loaded_terrain_path,
                'sim_mode_label': self._sim_mode_label if stack_running else ('外部终端运行中' if live_stack else '未运行'),
                'sim_suite_running': sim_running,
                'control_locked': self._control_locked,
                'auto_record': auto_rec,
                'sim_arena': sim_arena,
                'running_sim_arena': self._running_sim_arena if stack_running else None,
                'bag_recording': bool(self._bag_recorder_alive),
                'arena': arena,
                'switches': eff_switches,
                'quick_params': eff_quick,
                'mapping_mode': mapping_mode,
                'lamps': {
                    'sensor': 'green' if (loc_fresh and sensor_age < 1.0) else 'red',
                    'chassis': 'green' if (ch_fresh and self._chassis_status.get('online')) else ('yellow' if ch_fresh else 'red'),
                    'localization': 'green' if (loc_fresh and ('LOCKED' in loc_mode or (has_odom and loc_mode == 'PURE_LIO'))) else ('yellow' if loc_fresh else 'red'),
                    'navigation': 'green' if (nav_fresh and self._nav_status.get('nav_state') in ('NAVIGATING', 'HOLDING_GOAL', 'AT_GOAL')) else ('yellow' if nav_fresh else 'red'),
                },
                'localization': self._loc_status,
                'navigation': self._nav_status,
                'chassis': self._chassis_status,
                'optimizer': {
                    'running': opt_running,
                    'status': self._opt_status,
                    'output': self._opt_output,
                    'log_tail': self._opt_log[-80:],
                },
                'log_tail': self._stack_log[-60:],
            }
