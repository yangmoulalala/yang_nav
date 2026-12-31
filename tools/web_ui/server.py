"""yang_nav v2 单端口 5 标签页全中文响应式 WebUI 服务器。"""
from __future__ import annotations

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import mimetypes
from pathlib import Path
import signal
import sys
import threading
from urllib.parse import parse_qs, unquote, urlparse

from .terrain import TerrainEditor, preview_archive
from .v2_bridge import (
    MAPS_DIR,
    REPORTS_DIR,
    WORKSPACE,
    RosV2Bridge,
    _is_under_workspace,
    auto_generate_terrain,
    collect_terrain_catalog,
    ensure_configs,
    export_diag_zip,
    get_auto_record,
    get_nav_arena,
    get_nav_switches,
    get_quick_params,
    get_sim_arena,
    list_logs,
    list_replayable_bags,
    list_reports,
    list_selectable_maps,
    load_config_text,
    load_terrain_overlay,
    save_config_text,
    select_active_map,
    set_auto_record,
    set_nav_switches,
    set_sim_arena,
    strict_bool,
)

STATIC_DIR = Path(__file__).resolve().parent / 'static'
_CLIENT_DISCONNECT_ERRORS = (BrokenPipeError, ConnectionResetError, ConnectionAbortedError)
_MAX_JSON_BODY_BYTES = 16 * 1024 * 1024  # 16 MiB safety cap


class _DaemonThreadingHTTPServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True
    request_queue_size = 128


_PRIOR_PREVIEW_CACHE: dict[str, tuple[tuple[int, int], list[list[float]]]] = {}


def _finite_json(value):
    if isinstance(value, dict):
        return {k: _finite_json(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_finite_json(v) for v in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


class WebAppContext:
    def __init__(self) -> None:
        ensure_configs()
        self.bridge = RosV2Bridge()
        self.terrain = TerrainEditor()


class V2RequestHandler(BaseHTTPRequestHandler):
    ctx: WebAppContext

    def log_message(self, fmt: str, *args) -> None:
        return

    def send_json(self, code: int, data) -> None:
        raw = json.dumps(_finite_json(data), ensure_ascii=False, allow_nan=False).encode('utf-8')
        try:
            self.send_response(code)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(raw)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(raw)
        except _CLIENT_DISCONNECT_ERRORS:
            return

    def send_bytes(self, code: int, content_type: str, data: bytes, filename: str | None = None,
                   extra_headers: dict[str, str] | None = None) -> None:
        try:
            self.send_response(code)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            if filename:
                self.send_header('Content-Disposition', f'attachment; filename="{filename}"')
            for k, v in (extra_headers or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(data)
        except _CLIENT_DISCONNECT_ERRORS:
            return

    def read_json_body(self) -> dict:
        raw_len = (self.headers.get('Content-Length') or '0').strip()
        try:
            n = int(raw_len)
        except ValueError as exc:
            raise ValueError('Content-Length 请求头无效') from exc
        if n < 0:
            raise ValueError('Content-Length 不能为负数')
        if n == 0:
            return {}
        if n > _MAX_JSON_BODY_BYTES:
            raise ValueError(f'请求体过大（超过 {_MAX_JSON_BODY_BYTES // (1024 * 1024)} MiB 限制）')
        def _reject_nonfinite(tok: str):
            raise ValueError(f'请求包含非法数值: {tok}')
        obj = json.loads(self.rfile.read(n).decode('utf-8'), parse_constant=_reject_nonfinite)
        if not isinstance(obj, dict):
            raise ValueError('JSON 请求体必须是对象')
        return obj

    def do_GET(self) -> None:
        parsed = urlparse(self.path)
        route = parsed.path
        qs = parse_qs(parsed.query)
        try:
            if route == '/api/v2/state':
                return self.send_json(200, self.ctx.bridge.state_snapshot())
            if route == '/api/v2/auto_record':
                return self.send_json(200, {'auto_record': get_auto_record()})
            if route == '/api/v2/sim_arena':
                return self.send_json(200, {'sim_arena': get_sim_arena()})
            if route == '/api/v2/quick_params':
                return self.send_json(200, get_quick_params())
            if route == '/api/v2/maps_catalog':
                return self.send_json(200, list_selectable_maps())
            if route == '/api/v2/terrain_overlay':
                return self.send_json(200, load_terrain_overlay())
            if route == '/api/v2/configs':
                return self.send_json(200, {k: load_config_text(k) for k in ('hardware', 'navigation', 'sim', 'system')})
            if route == '/api/v2/terrain_catalog':
                return self.send_json(200, collect_terrain_catalog())
            if route == '/api/v2/reports':
                return self.send_json(200, {'reports': list_reports()})
            if route == '/api/v2/logs':
                return self.send_json(200, {'logs': list_logs()})
            if route == '/api/v2/replay_bags':
                return self.send_json(200, {'bags': list_replayable_bags()})
            if route == '/api/v2/diag_export':
                raw_sec = (qs.get('seconds') or ['60'])[0]
                try:
                    sec = max(5, min(3600, int(raw_sec)))
                except ValueError as exc:
                    raise ValueError('seconds 参数必须是有效整数') from exc
                return self.send_bytes(200, 'application/zip', export_diag_zip(sec), 'yang_nav_diag.zip')
            if route == '/api/v2/prior_preview':
                arena = get_nav_arena()
                mdir = (WORKSPACE / arena['prior_map_dir']).resolve()
                pts = []
                if _is_under_workspace(mdir) and mdir.is_dir():
                    p = mdir / 'prior_low.pcd'
                    if not p.is_file():
                        p = mdir / 'map.pcd'
                    if p.is_file() and _is_under_workspace(p):
                        st = p.stat()
                        pkey = str(p.resolve())
                        psig = (int(st.st_mtime_ns), int(st.st_size))
                        hit = _PRIOR_PREVIEW_CACHE.get(pkey)
                        if hit is not None and hit[0] == psig:
                            pts = hit[1]
                        else:
                            nav_terrain_src = str(WORKSPACE / 'src' / 'navigation' / 'nav_terrain')
                            if nav_terrain_src not in sys.path:
                                sys.path.insert(0, nav_terrain_src)
                            from nav_terrain.point_cloud import read_pcd
                            arr = read_pcd(p)
                            step = max(1, len(arr) // 1800)
                            pts = [[round(float(x), 3), round(float(y), 3)] for x, y in arr[::step, :2]]
                            if len(_PRIOR_PREVIEW_CACHE) > 16:
                                _PRIOR_PREVIEW_CACHE.clear()
                            _PRIOR_PREVIEW_CACHE[pkey] = (psig, pts)
                return self.send_json(200, {
                    'points': pts,
                    'length_m': arena['length_m'],
                    'width_m': arena['width_m'],
                    'prior_map_dir': arena['prior_map_dir'],
                })

            # ---- 完整交互式 WebUI 地形标注编辑器接口 ----
            if route == '/api/terrain':
                return self.send_json(200, self.ctx.terrain.snapshot())
            if route == '/api/terrain/preview':
                rev = (qs.get('revision') or [self.ctx.terrain.revision])[0]
                data, ctype = self.ctx.terrain.raster('preview', rev)
                return self.send_bytes(200, ctype, data)
            if route == '/api/terrain/owners':
                rev = (qs.get('revision') or [self.ctx.terrain.revision])[0]
                data, ctype = self.ctx.terrain.raster('owners', rev)
                return self.send_bytes(200, ctype, data)
            if route == '/api/terrain/patch':
                rev = (qs.get('revision') or [self.ctx.terrain.revision])[0]
                pid = int((qs.get('id') or ['0'])[0])
                return self.send_json(200, self.ctx.terrain.details(rev, pid))
            if route == '/api/terrain/project-preview':
                # Fix P0-8: preview_archive returns (png_bytes, meta_dict); send image/png + X-Terrain-Preview header!
                src_arg = (qs.get('source') or qs.get('path') or [''])[0]
                png_bytes, meta = preview_archive(src_arg)
                return self.send_bytes(
                    200, 'image/png', png_bytes,
                    extra_headers={'X-Terrain-Preview': json.dumps(_finite_json(meta), ensure_ascii=True, allow_nan=False)},
                )

            if route.startswith('/reports/'):
                rel = unquote(route.removeprefix('/reports/'))
                target = (REPORTS_DIR / rel).resolve()
                if not target.is_relative_to(REPORTS_DIR.resolve()) or not target.is_file():
                    return self.send_json(404, {'error': '报告文件不存在'})
                ctype = mimetypes.guess_type(str(target))[0] or 'application/octet-stream'
                return self.send_bytes(200, ctype, target.read_bytes())

            rel = 'index.html' if route in ('/', '') else route.lstrip('/')
            if rel.startswith('static/'):
                rel = rel.removeprefix('static/')
            target = (STATIC_DIR / rel).resolve()
            if not target.is_relative_to(STATIC_DIR.resolve()) or not target.is_file():
                return self.send_json(404, {'error': f'未找到资源: {route}'})
            ctype = mimetypes.guess_type(str(target))[0] or 'application/octet-stream'
            return self.send_bytes(200, ctype, target.read_bytes())
        except _CLIENT_DISCONNECT_ERRORS:
            return
        except Exception as exc:
            return self.send_json(400, {'error': str(exc)})

    def do_POST(self) -> None:
        route = urlparse(self.path).path
        try:
            body = self.read_json_body()
            if route.startswith('/api/terrain/'):
                op = route.removeprefix('/api/terrain/')
                if op == 'load':
                    op = 'open'
                if 'revision' not in body:
                    body['revision'] = self.ctx.terrain.revision
                if op == 'export' and 'output' not in body and 'out' in body:
                    body['output'] = body['out']
                res = self.ctx.terrain.action(op, body)
                if isinstance(res, dict):
                    res['state'] = self.ctx.terrain.snapshot()
                    if op in ('export', 'save_and_export') and res.get('output'):
                        exported_dir = str(res['output']).strip()
                        cur_arena = get_nav_arena()
                        auto_select = strict_bool(body.get('auto_select', False), False, 'auto_select')
                        if auto_select or exported_dir == cur_arena.get('prior_map_dir') or (
                            cur_arena.get('prior_map_dir') and exported_dir.startswith(cur_arena['prior_map_dir'] + '/')
                        ):
                            try:
                                select_active_map(exported_dir)
                                if auto_select and not get_nav_switches().get('use_prior_terrain_map', True):
                                    self.ctx.bridge.apply_switches({
                                        'use_prior_terrain_map': True,
                                        'match_on_startup': True,
                                        'continuous_match_correction': True,
                                    })
                                self.ctx.bridge.reload_running_map()
                                res['reloaded_active_map'] = True
                            except Exception as exc:
                                res['auto_select_warning'] = str(exc)
                return self.send_json(200, res)
            if route == '/api/v2/quick_launch':
                return self.send_json(200, self.ctx.bridge.quick_launch(
                    env_mode=str(body.get('env', 'real')),
                    venue=str(body.get('venue', 'custom')),
                    intent=str(body.get('intent', 'match')),
                    map_dir=str(body.get('map_dir', '')),
                    start=strict_bool(body.get('start', True), True, 'start'),
                    gui=strict_bool(body.get('gui', True), True, 'gui'),
                ))
            if route == '/api/v2/select_map':
                sel_res = select_active_map(
                    str(body.get('map_dir', '')),
                    str(body.get('terrain_file', '')),
                )
                if not get_nav_switches().get('use_prior_terrain_map', True):
                    set_nav_switches({
                        'use_prior_terrain_map': True,
                        'match_on_startup': True,
                        'continuous_match_correction': True,
                    })
                self.ctx.bridge.reload_running_map()
                sel_res['reloaded_live'] = True
                sel_res['switches'] = get_nav_switches()
                return self.send_json(200, sel_res)
            if route == '/api/v2/auto_record':
                return self.send_json(200, set_auto_record(strict_bool(body.get('enabled', True), True, 'enabled')))
            if route == '/api/v2/sim_arena':
                return self.send_json(200, set_sim_arena(str(body.get('arena', ''))))
            if route == '/api/v2/switches':
                return self.send_json(200, self.ctx.bridge.apply_switches(body))
            if route == '/api/v2/quick_params':
                return self.send_json(200, self.ctx.bridge.apply_quick_params(body))
            if route == '/api/v2/preset':
                return self.send_json(200, self.ctx.bridge.apply_scene_preset(
                    str(body.get('preset', '')),
                    str(body.get('map_dir', '')),
                ))
            if route == '/api/v2/mapping_mode':
                en = strict_bool(body.get('enabled', True), True, 'enabled')
                return self.send_json(200, self.ctx.bridge.apply_switches({
                    'use_prior_terrain_map': not en,
                    'match_on_startup': not en,
                    'continuous_match_correction': not en,
                }, reset_origin=en))
            if route == '/api/v2/map/save_current':
                return self.send_json(200, self.ctx.bridge.save_current_map(
                    str(body.get('name', '')),
                    str(body.get('session', '')),
                ))
            if route == '/api/v2/map/auto_terrain':
                return self.send_json(200, auto_generate_terrain(str(body.get('map_dir', ''))))
            if route == '/api/v2/stack/start':
                mode = str(body.get('mode', 'gazebo'))
                if 'transport' in body and 'mode' not in body:
                    mode = 'real' if str(body.get('transport')) == 'serial' else 'gazebo'
                arena = body.get('arena')
                return self.send_json(200, self.ctx.bridge.start_stack(
                    mode=mode,
                    gui=strict_bool(body.get('gui', True), True, 'gui'),
                    arena=str(arena) if arena is not None else None,
                ))
            if route == '/api/v2/stack/replay':
                return self.send_json(200, self.ctx.bridge.start_replay(
                    str(body.get('bag_path', '')),
                    body.get('rate', 1.0),
                    strict_bool(body.get('loop', False), False, 'loop'),
                ))
            if route == '/api/v2/stack/stop':
                return self.send_json(200, self.ctx.bridge.stop_stack())
            if route == '/api/v2/optimizer/start':
                return self.send_json(200, self.ctx.bridge.start_optimizer(body))
            if route == '/api/v2/optimizer/stop':
                return self.send_json(200, self.ctx.bridge.stop_optimizer())
            if route == '/api/v2/sim/run_suite':
                return self.send_json(200, self.ctx.bridge.run_light_sim_suite())
            if route == '/api/v2/loc/action':
                return self.send_json(200, self.ctx.bridge.publish_loc_cmd(body))
            if route == '/api/v2/nav/action':
                return self.send_json(200, self.ctx.bridge.publish_nav_cmd(body))
            if route.startswith('/api/v2/configs/'):
                name = route.removeprefix('/api/v2/configs/')
                return self.send_json(200, save_config_text(name, str(body.get('content', ''))))
            if route == '/api/v2/map/stitch180':
                import subprocess
                in_pcd = str(body.get('in_pcd', '')).strip()
                out_pcd = str(body.get('out_pcd', '')).strip()
                if not in_pcd or not out_pcd:
                    raise ValueError('请填写输入与输出点云路径')
                in_path = (WORKSPACE / in_pcd).resolve()
                out_path = (WORKSPACE / out_pcd).resolve()
                maps_root = MAPS_DIR.resolve()
                if not _is_under_workspace(in_path) or not in_path.is_file():
                    raise ValueError(f'输入点云不存在: {in_pcd}')
                if not out_path.is_relative_to(maps_root) or out_path.suffix.lower() != '.pcd':
                    raise ValueError('输出点云必须位于工作区 maps/ 目录下且以 .pcd 结尾')
                length = float(body.get('length', 8.0))
                width = float(body.get('width', 12.0))
                if not (math.isfinite(length) and math.isfinite(width) and 1.0 <= length <= 100.0 and 1.0 <= width <= 100.0):
                    raise ValueError('场地长宽必须在 1.0 ~ 100.0 米之间')
                cmd = [
                    sys.executable, str(WORKSPACE / 'tools' / 'cad_map' / 'stitch_half_field.py'),
                    '--in-pcd', str(in_path), '--out-pcd', str(out_path),
                    '--length', f'{length:.4f}', '--width', f'{width:.4f}',
                ]
                # Only use active terrain overlay center if caller explicitly matches the active map directory
                # (prevents stitching an RMUC 28x16m map around RMUL's 4x6m center!).
                if body.get('center_x') is not None and body.get('center_y') is not None:
                    cx = float(body['center_x'])
                    cy = float(body['center_y'])
                    if not (math.isfinite(cx) and math.isfinite(cy) and abs(cx) <= 1e4 and abs(cy) <= 1e4):
                        raise ValueError('中心点坐标 center_x/center_y 必须是有效有限数值')
                    cmd.extend(['--center-x', f'{cx:.4f}', '--center-y', f'{cy:.4f}'])
                else:
                    ov = load_terrain_overlay()
                    active_dir = (WORKSPACE / str(ov.get('prior_map_dir', ''))).resolve()
                    if (in_path.parent == active_dir and 'origin_x' in ov and 'origin_y' in ov
                            and 'span_x' in ov and 'span_y' in ov
                            and abs(float(ov['span_x']) - length) <= 1.0
                            and abs(float(ov['span_y']) - width) <= 1.0):
                        cx = float(ov['origin_x']) + 0.5 * float(ov['span_x'])
                        cy = float(ov['origin_y']) + 0.5 * float(ov['span_y'])
                        cmd.extend(['--center-x', f'{cx:.4f}', '--center-y', f'{cy:.4f}'])
                out = subprocess.check_output(
                    cmd, cwd=str(WORKSPACE), text=True, stderr=subprocess.STDOUT, timeout=120,
                )
                return self.send_json(200, {'ok': True, 'output': out.strip(), 'out_pcd': str(out_path.relative_to(WORKSPACE))})
            return self.send_json(404, {'error': f'未知接口: {route}'})
        except _CLIENT_DISCONNECT_ERRORS:
            return
        except Exception as exc:
            return self.send_json(400, {'error': str(exc)})


def _read_web_defaults() -> tuple[str, int]:
    try:
        import yaml
        cfg = yaml.safe_load(load_config_text('system')) or {}
        web = cfg.get('web') or {}
        host = str(web.get('host', '0.0.0.0') or '0.0.0.0').strip()
        port = int(web.get('port', 8080))
        if 1 <= port <= 65535:
            return host, port
    except Exception:
        pass
    return '0.0.0.0', 8080


def main(argv=None) -> int:
    def_host, def_port = _read_web_defaults()
    ap = argparse.ArgumentParser(description='yang_nav v2 全中文响应式 WebUI')
    ap.add_argument('--host', default=def_host)
    ap.add_argument('--port', type=int, default=def_port)
    args = ap.parse_args(argv)

    ctx = WebAppContext()
    handler_cls = type('BoundV2Handler', (V2RequestHandler,), {'ctx': ctx})
    httpd = _DaemonThreadingHTTPServer((args.host, args.port), handler_cls)

    shutdown_started = threading.Event()

    def _on_term_signal(signum, _frame):
        if not shutdown_started.is_set():
            shutdown_started.set()
            print(f'[yang_nav v2 控制台] 收到退出信号 ({signum})，正在安全关闭子进程组…', flush=True)
            threading.Thread(target=httpd.shutdown, daemon=True).start()

    for sig in (signal.SIGTERM, signal.SIGHUP):
        try:
            signal.signal(sig, _on_term_signal)
        except Exception:
            pass

    print(f'[yang_nav v2 控制台] 已启动：http://{args.host}:{args.port}')
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        ctx.bridge.shutdown()
        httpd.server_close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
