"""terrain_v2: Unified 2.5D terrain binary exporter for C++ sentry_nav_core.

Binary layout of terrain.bin (little-endian, zero external C++ deps):
  Header (36 bytes):
    8s  magic = b"PNAVTRN2"
    u32 version = 2
    u32 width (W)
    u32 height (H)
    f32 resolution (m/cell)
    f32 origin_x (m)
    f32 origin_y (m)
    f32 tunnel_trigger_margin_m (m)
  Payload (row-major [H, W], row 0 = origin_y):
    uint8[H*W]   label          (0=FLAT, 1=OBSTACLE/WALL, 2=SLOPE, 3=STEP_L1, 4=STEP_L2,
                                 5=FLY_SLOPE, 6=STEP_HIGH, 7=TUNNEL, 8=UNDULATION, 255=UNKNOWN)
    uint8[H*W]   tunnel_trigger (1 inside TUNNEL dilated by tunnel_trigger_margin_m, else 0)
    float32[H*W] z_ground       (m, NaN = unknown)
    float32[H*W] clearance      (m, inf = open sky)
    float32[H*W] dir_rad        (rad in [0, 2pi), uphill / tunnel axis direction)
"""
from pathlib import Path
import json
import math
import struct

import numpy as np
from scipy import ndimage

from nav_terrain.terrain_map import (
    FLAT, HARD_FORBIDDEN, OBSTACLE, SLOPE, TUNNEL, UNKNOWN, LABELS, TerrainMap, decode_angle,
)

MAGIC = b'PNAVTRN2'
HEADER_STRUCT = struct.Struct('<8sIIIffff')

V2_COLORS = {
    0: (76, 175, 80),     # FLAT
    1: (244, 67, 54),     # OBSTACLE / PHYSICAL WALL
    2: (255, 152, 0),     # SLOPE / FORTRESS RAMP
    3: (255, 235, 59),    # STEP_L1
    4: (156, 39, 176),    # STEP_L2
    5: (0, 188, 212),     # FLY_SLOPE
    6: (0, 242, 255),     # STEP_HIGH
    7: (63, 81, 181),     # TUNNEL
    8: (233, 30, 99),     # UNDULATION
    HARD_FORBIDDEN: (186, 28, 110),  # HARD_FORBIDDEN (never ray-cleared)
    UNKNOWN: (128, 128, 128),
}


def compute_tunnel_trigger(terrain: np.ndarray, resolution: float, margin_m: float) -> np.ndarray:
    """Dilate TUNNEL cells by margin_m (default 1.0 m) for drift-tolerant pre-ducking."""
    tunnel_mask = (terrain == TUNNEL)
    if not tunnel_mask.any() or margin_m <= 0.0:
        return tunnel_mask.astype(np.uint8)
    dist = ndimage.distance_transform_edt(~tunnel_mask) * float(resolution)
    return (dist <= float(margin_m)).astype(np.uint8)


def propagate_approach_directions(
    label: np.ndarray,
    trigger: np.ndarray,
    dir_rad: np.ndarray,
    resolution: float,
) -> np.ndarray:
    """Propagate nearest TUNNEL / SLOPE axis direction into approach trigger rings (Fix P1-2)."""
    out = dir_rad.copy()
    tunnel_mask = (label == TUNNEL)
    if tunnel_mask.any():
        _, (ir, ic) = ndimage.distance_transform_edt(~tunnel_mask, return_indices=True)
        ring = (trigger > 0) & (~tunnel_mask)
        out[ring] = dir_rad[ir[ring], ic[ring]]
    slope_mask = (label == SLOPE)
    if slope_mask.any():
        dist, (ir, ic) = ndimage.distance_transform_edt(~slope_mask, return_indices=True)
        ring = (dist * float(resolution) <= 0.40) & (~slope_mask) & (trigger == 0)
        out[ring] = dir_rad[ir[ring], ic[ring]]
    return out


def _write_pcd_xyz_binary(path: Path, pts: np.ndarray) -> int:
    pts = np.ascontiguousarray(pts, dtype='<f4')
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + '.tmp')
    hdr = (
        '# .PCD v0.7 - Point Cloud Data file format\n'
        'VERSION 0.7\n'
        'FIELDS x y z\n'
        'SIZE 4 4 4\n'
        'TYPE F F F\n'
        'COUNT 1 1 1\n'
        f'WIDTH {len(pts)}\n'
        'HEIGHT 1\n'
        'VIEWPOINT 0 0 0 1 0 0 0\n'
        f'POINTS {len(pts)}\n'
        'DATA binary\n'
    ).encode('ascii')
    with open(tmp, 'wb') as f:
        f.write(hdr)
        f.write(pts.tobytes())
        f.flush()
    tmp.replace(path)
    return int(len(pts))


def _apply_se2_points(pts: np.ndarray, tx: float, ty: float, yaw_deg: float) -> np.ndarray:
    """Apply 2D rigid transform p_new = R(yaw_deg) * p + [tx, ty] on XY while preserving Z."""
    if len(pts) == 0:
        return pts
    rad = math.radians(float(yaw_deg))
    c, s = math.cos(rad), math.sin(rad)
    src = np.asarray(pts, dtype=np.float64)
    out = src.copy()
    x = src[:, 0]
    y = src[:, 1]
    out[:, 0] = c * x - s * y + float(tx)
    out[:, 1] = s * x + c * y + float(ty)
    return out


def _infer_legacy_se2_for_terrain(pts: np.ndarray, tmap: TerrainMap):
    """Best-effort 0/90/180/270-deg + translation alignment when exporting legacy .surf.npz without source_transform."""
    if len(pts) == 0:
        return None
    if tmap.elevation is not None:
        valid = np.isfinite(tmap.elevation)
    else:
        valid = (tmap.terrain != UNKNOWN)
    rows, cols = np.nonzero(valid)
    if rows.size == 0:
        return (0.0, 0.0, 0.0)
    ox, oy = float(tmap.origin[0]), float(tmap.origin[1])
    res = float(tmap.resolution)
    tx_vals = ox + (cols.astype(np.float64) + 0.5) * res
    ty_vals = oy + (rows.astype(np.float64) + 0.5) * res
    tx0, tx1 = float(tx_vals.min()), float(tx_vals.max())
    ty0, ty1 = float(ty_vals.min()), float(ty_vals.max())
    t_cx, t_cy = 0.5 * (tx0 + tx1), 0.5 * (ty0 + ty1)
    t_sx, t_sy = tx1 - tx0, ty1 - ty0

    px0, px1 = float(pts[:, 0].min()), float(pts[:, 0].max())
    py0, py1 = float(pts[:, 1].min()), float(pts[:, 1].max())
    p_cx, p_cy = 0.5 * (px0 + px1), 0.5 * (py0 + py1)
    p_sx, p_sy = px1 - px0, py1 - py0

    if math.hypot(p_cx - t_cx, p_cy - t_cy) <= 0.25 and abs(p_sx - t_sx) <= 0.6 and abs(p_sy - t_sy) <= 0.6:
        return (0.0, 0.0, 0.0)

    cand_yaws = []
    if abs(p_sx - t_sx) <= 0.8 and abs(p_sy - t_sy) <= 0.8:
        cand_yaws.extend([0.0, 180.0])
    if abs(p_sx - t_sy) <= 0.8 and abs(p_sy - t_sx) <= 0.8:
        cand_yaws.extend([90.0, -90.0])
    if not cand_yaws:
        return None

    step = max(1, len(pts) // 8000)
    sample = pts[::step]
    h, w = tmap.terrain.shape
    best = None
    best_score = -1.0
    elev = tmap.elevation if tmap.elevation is not None else None
    for yaw in cand_yaws:
        rad = math.radians(yaw)
        c, s = math.cos(rad), math.sin(rad)
        rcx = c * p_cx - s * p_cy
        rcy = s * p_cx + c * p_cy
        tx = t_cx - rcx
        ty = t_cy - rcy
        q = _apply_se2_points(sample, tx, ty, yaw)
        cc = np.floor((q[:, 0] - ox) / res).astype(np.int64)
        rr = np.floor((q[:, 1] - oy) / res).astype(np.int64)
        inb = (cc >= 0) & (cc < w) & (rr >= 0) & (rr < h)
        if not inb.any():
            continue
        ri, ci = rr[inb], cc[inb]
        valid_ratio = float(valid[ri, ci].mean())
        score = valid_ratio
        if elev is not None:
            zg = elev[ri, ci]
            ok_z = np.isfinite(zg)
            if ok_z.any():
                # Prefer alignments where mesh points match surface elevation / obstacle walls
                dz = np.abs(q[inb, 2][ok_z] - zg[ok_z])
                score += 0.5 * float((dz <= 0.15).mean())
                obs_hit = (tmap.terrain[ri, ci] == OBSTACLE) & (q[inb, 2] >= 0.15)
                score += 0.3 * float(obs_hit.mean())
        # Tiny tie-breaker favoring smaller rotation on point-symmetric arenas
        score -= 1e-4 * abs(yaw)
        if score > best_score:
            best_score = score
            best = (tx, ty, yaw)
    return best


def write_prior_low_pcd_from_mesh(
    path: Path,
    mesh_path: Path,
    *,
    z_min: float = 0.05,
    z_max: float = 1.20,
    spacing: float = 0.02,
    voxel: float = 0.05,
    step_offset_mm=None,
    source_transform: dict | None = None,
    target_tmap: TerrainMap | None = None,
) -> int:
    """Sample a 3D STEP/STL/NPZ field mesh directly into a low-band prior_low.pcd.

    Unlike label-based synthesis, this preserves ALL true 3D geometry (fortresses,
    steps, slopes, walls, and tunnel facades) for accurate LiDAR localization matching.
    Applies any recorded set_origin() SE2 transform so prior_low.pcd stays strictly aligned
    with terrain.bin.
    """
    from nav_terrain.mesh_io import STEP_SUFFIXES, load_mesh

    mesh_path = Path(mesh_path)
    suffix = mesh_path.suffix.lower()
    is_rmul_step = suffix in STEP_SUFFIXES and mesh_path.stem.casefold() == 'rmul2027_3v3_v1.0.0'
    is_rmuc_step = suffix in STEP_SUFFIXES and mesh_path.stem.casefold() == 'rmuc2027_v1.0.0'
    if step_offset_mm is None and isinstance(source_transform, dict) and source_transform.get('step_offset_mm') is not None:
        raw_off = source_transform['step_offset_mm']
        if isinstance(raw_off, (list, tuple)) and len(raw_off) == 3:
            step_offset_mm = tuple(float(v) for v in raw_off)
    if step_offset_mm is None:
        if is_rmul_step:
            step_offset_mm = (6000.0, 0.0, -4000.0)
        elif is_rmuc_step:
            step_offset_mm = (0.0, 1624.3, -1941.0)
        else:
            step_offset_mm = (0.0, 0.0, 0.0)

    tri = load_mesh(mesh_path, step_offset_mm=step_offset_mm)
    if is_rmul_step:
        tri = np.stack([tri[..., 2], -tri[..., 0], -tri[..., 1]], axis=-1)

    if len(tri) == 0:
        return 0
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    cross = np.cross(b - a, c - a)
    area = 0.5 * np.linalg.norm(cross, axis=1)
    total = float(area.sum())
    if total <= 0.0:
        return 0
    n = max(1, int(total / (spacing ** 2)))
    rng = np.random.default_rng(42)
    idx = rng.choice(len(tri), n, p=area / total)
    u, v = rng.random(n), rng.random(n)
    flip = (u + v) > 1.0
    u[flip], v[flip] = 1.0 - u[flip], 1.0 - v[flip]
    pts = a[idx] + u[:, None] * (b[idx] - a[idx]) + v[:, None] * (c[idx] - a[idx])
    normals = cross[idx]
    n_norm = np.linalg.norm(normals, axis=1, keepdims=True)
    nz_abs = np.abs(np.divide(normals[:, 2], n_norm[:, 0], out=np.ones(len(pts)), where=n_norm[:, 0] > 1e-12))

    if isinstance(source_transform, dict):
        pts = _apply_se2_points(
            pts,
            float(source_transform.get('tx', 0.0)),
            float(source_transform.get('ty', 0.0)),
            float(source_transform.get('yaw_deg', 0.0)),
        )
    elif target_tmap is not None:
        inferred = _infer_legacy_se2_for_terrain(pts, target_tmap)
        if inferred is None:
            return 0
        tx, ty, yaw_deg = inferred
        if abs(tx) > 1e-6 or abs(ty) > 1e-6 or abs(yaw_deg) > 1e-6:
            pts = _apply_se2_points(pts, tx, ty, yaw_deg)

    if target_tmap is not None and target_tmap.elevation is not None:
        from nav_terrain.terrain_map import FLY_SLOPE, STEP_L1, STEP_L2, UNDULATION
        elev = np.asarray(target_tmap.elevation, dtype=np.float64)
        lab = np.asarray(target_tmap.terrain, dtype=np.uint8)
        flat_vals = elev[(lab == FLAT) & np.isfinite(elev)]
        z_floor = float(np.median(flat_vals)) if flat_vals.size >= 10 else 0.0
        ox, oy = float(target_tmap.origin[0]), float(target_tmap.origin[1])
        res = float(target_tmap.resolution)
        h, w = lab.shape
        passable_2d = np.isin(
            lab, [FLAT, SLOPE, TUNNEL, STEP_L1, STEP_L2, FLY_SLOPE, UNDULATION]
        ) & np.isfinite(elev)
        z_ground_2d = np.full((h, w), z_floor, dtype=np.float64)
        if passable_2d.any():
            _, (ir, ic) = ndimage.distance_transform_edt(~passable_2d, return_indices=True)
            z_ground_2d = elev[ir, ic]
        cc = np.floor((pts[:, 0] - ox) / res).astype(np.int64)
        rr = np.floor((pts[:, 1] - oy) / res).astype(np.int64)
        inb = (cc >= 0) & (cc < w) & (rr >= 0) & (rr < h)
        z_ref = np.full(len(pts), z_floor, dtype=np.float64)
        if inb.any():
            z_ref[inb] = z_ground_2d[rr[inb], cc[inb]]
        z_rel = pts[:, 2] - z_ref
        # Strip flat horizontal floor sheets (<10 deg incline, nz_abs > 0.985) below z_min,
        # while keeping ALL vertical walls, perimeter fences, step risers, and sloped features!
        keep = (z_rel >= float(z_min)) & (z_rel <= float(z_max))
        keep &= ~((nz_abs > 0.985) & (z_rel < max(0.08, float(z_min))))
        pts = pts[keep]
    else:
        pts = pts[(pts[:, 2] >= z_min) & (pts[:, 2] <= z_max)]
    if len(pts) == 0:
        return 0

    keys = np.floor(pts / voxel).astype(np.int64)
    _, inv = np.unique(keys, axis=0, return_inverse=True)
    inv = inv.ravel()
    cnt = np.bincount(inv)
    pts = np.stack([np.bincount(inv, pts[:, i]) / cnt for i in range(3)], axis=1)
    return _write_pcd_xyz_binary(path, pts)


def write_prior_low_pcd_from_pcd(
    path: Path,
    src_pcd: Path,
    *,
    z_min: float = 0.08,
    z_max: float = 1.20,
    voxel: float = 0.05,
    source_transform: dict | None = None,
    target_tmap: TerrainMap | None = None,
) -> int:
    """Transform and downsample a scanned PCD source into the exported terrain coordinate frame.

    Strictly removes floor sheets using ``target_tmap`` ground elevation so ``prior_low.pcd``
    only contains vertical wall / obstacle geometry (never flat floor returns!).
    """
    from nav_terrain.point_cloud import read_pcd
    from nav_terrain.terrain_map import FLY_SLOPE, STEP_L1, STEP_L2, UNDULATION

    pts = np.asarray(read_pcd(src_pcd), dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] < 3 or len(pts) == 0:
        return 0
    pts = pts[:, :3]
    pts = pts[np.all(np.isfinite(pts), axis=1)]
    if len(pts) == 0:
        return 0

    if isinstance(source_transform, dict):
        pts = _apply_se2_points(
            pts,
            float(source_transform.get('tx', 0.0)),
            float(source_transform.get('ty', 0.0)),
            float(source_transform.get('yaw_deg', 0.0)),
        )
    elif target_tmap is not None:
        inferred = _infer_legacy_se2_for_terrain(pts, target_tmap)
        if inferred is None:
            return 0
        tx, ty, yaw_deg = inferred
        if abs(tx) > 1e-6 or abs(ty) > 1e-6 or abs(yaw_deg) > 1e-6:
            pts = _apply_se2_points(pts, tx, ty, yaw_deg)

    rel_min = max(0.08, float(z_min))
    rel_max = max(rel_min + 0.15, float(z_max))

    if target_tmap is not None and target_tmap.elevation is not None:
        elev = np.asarray(target_tmap.elevation, dtype=np.float64)
        lab = np.asarray(target_tmap.terrain, dtype=np.uint8)
        flat_vals = elev[(lab == FLAT) & np.isfinite(elev)]
        z_floor = float(np.median(flat_vals)) if flat_vals.size >= 10 else 0.0
        ox, oy = float(target_tmap.origin[0]), float(target_tmap.origin[1])
        res = float(target_tmap.resolution)
        h, w = lab.shape
        cc = np.floor((pts[:, 0] - ox) / res).astype(np.int64)
        rr = np.floor((pts[:, 1] - oy) / res).astype(np.int64)
        inb = (cc >= 0) & (cc < w) & (rr >= 0) & (rr < h)
        # Base ground reference per cell: exact passable ground elevation on passable cells,
        # and nearest-passable elevation on OBSTACLE/UNKNOWN cells so multi-elevation walls
        # keep lower wall slices down to local_ground + rel_min instead of global modal z_floor.
        passable_2d = np.isin(
            lab, [FLAT, SLOPE, TUNNEL, STEP_L1, STEP_L2, FLY_SLOPE, UNDULATION]
        ) & np.isfinite(elev)
        z_ground_2d = np.full((h, w), z_floor, dtype=np.float64)
        if passable_2d.any():
            _, (ir, ic) = ndimage.distance_transform_edt(~passable_2d, return_indices=True)
            z_ground_2d = elev[ir, ic]
        z_ref = np.full(len(pts), z_floor, dtype=np.float64)
        if inb.any():
            z_ref[inb] = z_ground_2d[rr[inb], cc[inb]]
        z_rel = pts[:, 2] - z_ref
        pts = pts[(z_rel >= rel_min) & (z_rel <= rel_max)]
    else:
        pts = pts[(pts[:, 2] >= rel_min) & (pts[:, 2] <= rel_max)]

    if len(pts) == 0:
        return 0

    keys = np.floor(pts / voxel).astype(np.int64)
    _, inv = np.unique(keys, axis=0, return_inverse=True)
    inv = inv.ravel()
    cnt = np.bincount(inv)
    pts = np.stack([np.bincount(inv, pts[:, i]) / cnt for i in range(3)], axis=1)
    return _write_pcd_xyz_binary(path, pts)


def write_prior_low_pcd_from_terrain(path: Path, tmap: TerrainMap) -> int:
    """Fallback synthesizer when no 3D STEP/STL mesh source is available."""
    label = np.asarray(tmap.terrain, dtype=np.uint8)
    obs = (label == OBSTACLE) | (label == HARD_FORBIDDEN)
    # Keep obstacle boundary cells (real vertical wall faces) to match LiDAR wall returns cleanly
    eroded = ndimage.binary_erosion(obs, structure=np.ones((3, 3), dtype=bool), border_value=1)
    wall_edges = obs & (~eroded)
    if not wall_edges.any():
        wall_edges = obs
    rows, cols = np.nonzero(wall_edges)
    if rows.size == 0:
        return 0

    ox, oy = float(tmap.origin[0]), float(tmap.origin[1])
    res = float(tmap.resolution)
    xs = ox + (cols.astype(np.float32) + 0.5) * res
    ys = oy + (rows.astype(np.float32) + 0.5) * res
    if tmap.elevation is not None:
        z_top = np.asarray(tmap.elevation, dtype=np.float32)[rows, cols]
        z_top = np.where(np.isfinite(z_top), np.clip(z_top, 0.35, 0.90), 0.42)
    else:
        z_top = np.full_like(xs, 0.42)

    # Extrude vertical wall faces from floor up to true obstacle top height (matches RMUL 0.42m / RMUC walls!)
    layers = []
    for frac in (0.22, 0.42, 0.62, 0.82, 0.98):
        z_layer = np.maximum(0.09, z_top * frac)
        layers.append(np.column_stack((xs, ys, z_layer)))
    pts = np.vstack(layers).astype(np.float32)

    # Voxel-downsample to 0.05m so point density matches CAD prior_low.pcd (~25k-45k pts)
    keys = np.floor(pts / 0.05).astype(np.int32)
    _, uniq_idx = np.unique(keys, axis=0, return_index=True)
    pts = np.ascontiguousarray(pts[np.sort(uniq_idx)], dtype='<f4')
    return _write_pcd_xyz_binary(path, pts)


def write_terrain_bin(
    path: Path,
    tmap: TerrainMap,
    tunnel_trigger_margin_m: float = 1.0,
) -> dict:
    """Write terrain.bin atomically and return summary metadata."""
    tmap.validate()
    h, w = tmap.height, tmap.width
    label = np.ascontiguousarray(tmap.terrain, dtype=np.uint8)
    trigger = np.ascontiguousarray(
        compute_tunnel_trigger(label, tmap.resolution, tunnel_trigger_margin_m),
        dtype=np.uint8,
    )
    if tmap.elevation is not None:
        z_ground = np.ascontiguousarray(tmap.elevation, dtype=np.float32)
    else:
        z_ground = np.zeros((h, w), dtype=np.float32)
    if tmap.clearance is not None:
        clearance = np.ascontiguousarray(tmap.clearance, dtype=np.float32)
    else:
        clearance = np.full((h, w), np.inf, dtype=np.float32)
    raw_dir = np.ascontiguousarray(decode_angle(tmap.direction), dtype=np.float32)
    dir_rad = np.ascontiguousarray(
        propagate_approach_directions(label, trigger, raw_dir, tmap.resolution),
        dtype=np.float32,
    )

    header = HEADER_STRUCT.pack(
        MAGIC, 2, int(w), int(h),
        float(tmap.resolution), float(tmap.origin[0]), float(tmap.origin[1]),
        float(tunnel_trigger_margin_m),
    )
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + '.tmp')
    with open(tmp, 'wb') as f:
        f.write(header)
        f.write(label.tobytes())
        f.write(trigger.tobytes())
        f.write(z_ground.tobytes())
        f.write(clearance.tobytes())
        f.write(dir_rad.tobytes())
        f.flush()
    tmp.replace(path)

    return {
        'format': 'pnav_terrain_v2',
        'width': int(w),
        'height': int(h),
        'resolution': float(tmap.resolution),
        'origin': [float(tmap.origin[0]), float(tmap.origin[1])],
        'tunnel_trigger_margin_m': float(tunnel_trigger_margin_m),
        'tunnel_cells': int(np.count_nonzero(label == TUNNEL)),
        'tunnel_trigger_cells': int(np.count_nonzero(trigger)),
        'slope_cells': int(np.count_nonzero(label == SLOPE)),
        'obstacle_cells': int(np.count_nonzero(label == OBSTACLE)),
        'hard_forbidden_cells': int(np.count_nonzero(label == HARD_FORBIDDEN)),
        'flat_cells': int(np.count_nonzero(label == FLAT)),
        'unknown_cells': int(np.count_nonzero(label == UNKNOWN)),
        'labels': {str(k): v for k, v in LABELS.items()},
    }


def read_terrain_bin(path: Path) -> dict:
    """Read terrain.bin back into numpy arrays (used in Python tests and light_sim)."""
    raw = Path(path).read_bytes()
    if len(raw) < HEADER_STRUCT.size:
        raise ValueError(f'Truncated terrain.bin header ({len(raw)}B < {HEADER_STRUCT.size}B): {path}')
    magic, version, w, h, res, ox, oy, margin = HEADER_STRUCT.unpack_from(raw, 0)
    if magic != MAGIC or version != 2:
        raise ValueError(f'Invalid terrain.bin header: magic={magic!r}, version={version}')
    n = w * h
    if n == 0 or n > 40_000_000:
        raise ValueError(f'Invalid terrain.bin grid dimensions: {w}x{h}')
    if not (math.isfinite(res) and res > 1e-4 and math.isfinite(ox) and math.isfinite(oy)
            and math.isfinite(margin) and 0.0 <= margin <= 10.0):
        raise ValueError(
            f'Invalid terrain.bin header floats: res={res}, origin=({ox},{oy}), margin={margin}'
        )
    expected_len = HEADER_STRUCT.size + 14 * n
    if len(raw) < expected_len:
        raise ValueError(f'Truncated terrain.bin payload ({len(raw)}B < {expected_len}B): {path}')
    off = HEADER_STRUCT.size
    label = np.frombuffer(raw, np.uint8, n, off).reshape(h, w).copy(); off += n
    trigger = np.frombuffer(raw, np.uint8, n, off).reshape(h, w).copy(); off += n
    z_ground = np.frombuffer(raw, np.float32, n, off).reshape(h, w).copy(); off += 4 * n
    clearance = np.frombuffer(raw, np.float32, n, off).reshape(h, w).copy(); off += 4 * n
    dir_rad = np.frombuffer(raw, np.float32, n, off).reshape(h, w).copy()
    return {
        'width': w, 'height': h, 'resolution': res,
        'origin': (ox, oy), 'tunnel_trigger_margin_m': margin,
        'label': label, 'tunnel_trigger': trigger,
        'z_ground': z_ground, 'clearance': clearance, 'dir_rad': dir_rad,
    }


def export_v2(
    tmap: TerrainMap,
    out_dir: Path,
    source: str = '',
    tunnel_trigger_margin_m: float = 1.0,
    extra_meta: dict = None,
) -> dict:
    """Export unified v2 terrain bundle (terrain.bin, terrain.msgpack, terrain.json, terrain.png)."""
    from nav_terrain.terrain_export import write_png
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    tmap.save(out / 'terrain.msgpack')
    meta = write_terrain_bin(out / 'terrain.bin', tmap, tunnel_trigger_margin_m=tunnel_trigger_margin_m)
    meta['source'] = str(source)
    meta['frame'] = 'self_field'
    if extra_meta:
        meta.update(extra_meta)
    tmp_json = out / '.terrain.json.tmp'
    tmp_json.write_text(json.dumps(meta, indent=2, ensure_ascii=False), encoding='utf-8')
    tmp_json.replace(out / 'terrain.json')
    preview = np.zeros((tmap.height, tmap.width, 3), dtype=np.uint8)
    for k, rgb in V2_COLORS.items():
        preview[tmap.terrain == k] = rgb
    write_png(out / 'terrain.png', preview)
    return meta


def build_auto_flat_terrain_from_cloud(
    pcd_path: Path,
    out_dir: Path,
    *,
    cloud_res: float = 0.05,
    obs_z_min_m: float = 0.08,
    obs_z_max_m: float = 1.20,
    min_clear_m: float = 0.20,
    roof_height_m: float = 0.50,
    tunnel_trigger_margin_m: float = 1.0,
) -> dict:
    """Auto-classify a scanned indoor room 3D point cloud (map_full.pcd) into a runnable terrain bundle.

    Produces:
      - ``out_dir/auto_terrain.surf.npz`` (editable in WebUI Terrain Editor to refine or paint virtual tunnels/slopes)
      - ``out_dir/terrain.bin``, ``terrain.msgpack``, ``terrain.json``, ``terrain.png``, ``nav_map.*``
      - ``out_dir/prior_low.pcd`` (preserved if already present; otherwise extracted from wall points)
    """
    from nav_terrain.point_cloud import read_pcd
    from nav_terrain.surface_project import Project
    from nav_terrain.surface_seg import SegParams
    from nav_terrain.terrain_export import ExportConfig, export as export_full

    pcd_path = Path(pcd_path)
    out_dir = Path(out_dir)
    pts = np.asarray(read_pcd(pcd_path), dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] < 3 or len(pts) < 30:
        raise ValueError(f'点云点数不足，无法自动生成地形: {pcd_path.name} ({len(pts)} 点)')
    pts = pts[:, :3]
    pts = pts[np.all(np.isfinite(pts), axis=1)]
    if len(pts) < 30:
        raise ValueError(f'有效点云点数不足: {pcd_path.name}')

    # Robustly estimate modal floor elevation z_floor ONLY when genuine ground points exist
    # (never shift or overwrite wall-only prior_low.pcd clouds that lack floor returns!).
    z_floor = 0.0
    is_wall_only_prior = (pcd_path.name == 'prior_low.pcd')
    low_z = pts[(pts[:, 2] >= -0.50) & (pts[:, 2] <= 0.60), 2]
    if not is_wall_only_prior and len(low_z) >= 20:
        edges = np.arange(-0.52, 0.64, 0.02)
        hist, _ = np.histogram(low_z, bins=edges)
        peak = int(np.argmax(hist))
        z_floor_raw = float(0.5 * (edges[peak] + edges[peak + 1]))
        floor_support = int(hist[peak])
        # Only normalize when the lowest dense horizontal mode clearly represents a floor sheet.
        if abs(z_floor_raw) > 0.03 and floor_support >= max(20, int(0.05 * len(pts))):
            pts = pts.copy()
            pts[:, 2] -= z_floor_raw
            if pcd_path.name == 'map_full.pcd':
                _write_pcd_xyz_binary(pcd_path, pts)

    # Build a standard Surface Project so the result is both immediately runnable AND editable in WebUI!
    params = SegParams(
        resolution=cloud_res,
        cloud_res=cloud_res,
        cloud_z_min=z_floor - 0.30,
        cloud_z_max=z_floor + max(1.50, obs_z_max_m + 0.30),
        min_clear=min_clear_m,
        roof_height=roof_height_m,
    )
    proj = Project.from_cloud(pts, params, str(pcd_path), log=lambda *_a, **_k: None)

    floor_ids: list[int] = []
    tunnel_ids: list[int] = []
    obs_ids: list[int] = []
    incline_arr = proj.stats.get('incline')
    for pid in proj.ids():
        mask = (proj.owner == pid)
        if not mask.any():
            continue
        z_med = float(np.nanmedian(proj.surf.z[mask]))
        cl_vals = proj.surf.clearance[mask]
        finite_cl = cl_vals[np.isfinite(cl_vals)]
        tilt = float(incline_arr[pid]) if (incline_arr is not None and pid < len(incline_arr)) else 0.0
        if abs(z_med - z_floor) <= 0.12 and tilt <= 16.0:
            if finite_cl.size > 0 and (finite_cl.size / float(cl_vals.size)) >= 0.45:
                cl_med = float(np.median(finite_cl))
                if 0.18 <= cl_med <= 0.42:
                    tunnel_ids.append(pid)
                    continue
            floor_ids.append(pid)
        else:
            obs_ids.append(pid)

    if floor_ids:
        proj.set_ann(floor_ids, type=FLAT, passable=True)
    for pid in tunnel_ids:
        # Estimate principal tunnel axis via 2D PCA so yaw alignment / direction field is valid.
        tys, txs = np.where(proj.owner == pid)
        tunnel_dir_deg = None
        if len(txs) >= 4:
            tpts = np.column_stack([txs.astype(float), tys.astype(float)])
            tpts -= tpts.mean(axis=0)
            _, eigvecs = np.linalg.eigh(tpts.T @ tpts)
            axis = eigvecs[:, -1]
            tunnel_dir_deg = math.degrees(math.atan2(float(axis[1]), float(axis[0]))) % 360.0
        proj.set_ann([pid], type=TUNNEL, passable=True, dir=tunnel_dir_deg)
    if obs_ids:
        proj.set_ann(obs_ids, type=OBSTACLE, passable=False)

    # Fallback: if input PCD had no floor points at all (legacy prior_low.pcd), synthesize a flat interior floor
    # inside the wall bounding box so the room is still navigable rather than completely UNKNOWN!
    tmap, rep = proj.terrain_map()
    if int(np.count_nonzero(tmap.terrain == FLAT)) < 25:
        h, w = tmap.terrain.shape
        ox, oy = float(tmap.origin[0]), float(tmap.origin[1])
        res = float(tmap.resolution)
        wall_pts = pts[(pts[:, 2] >= z_floor + obs_z_min_m) & (pts[:, 2] <= z_floor + obs_z_max_m)]
        wall_mask = np.zeros((h, w), dtype=bool)
        if len(wall_pts) > 0:
            cc = np.floor((wall_pts[:, 0] - ox) / res).astype(np.int64)
            rr = np.floor((wall_pts[:, 1] - oy) / res).astype(np.int64)
            inb = (cc >= 0) & (cc < w) & (rr >= 0) & (rr < h)
            wall_mask[rr[inb], cc[inb]] = True
        # Interior of wall bounding box (inset 1 cell from border) becomes FLAT; wall cells become OBSTACLE
        interior = np.zeros((h, w), dtype=bool)
        if h > 2 and w > 2:
            interior[1:-1, 1:-1] = True
        terrain = np.full((h, w), UNKNOWN, dtype=np.uint8)
        terrain[interior] = FLAT
        terrain[wall_mask] = OBSTACLE
        elev = np.where(terrain == FLAT, np.float32(z_floor),
                        np.where(terrain == OBSTACLE, np.float32(z_floor + 0.45), np.float32(np.nan)))
        clear = np.full((h, w), np.float32(np.inf), dtype=np.float32)
        tmap = TerrainMap(terrain, np.zeros((h, w), dtype=np.uint8), res, (ox, oy),
                          elevation=elev, clearance=clear)
        tmap.extra['frame'] = 'map'
        tmap.extra['source'] = str(pcd_path)
    else:
        # Also mark any overhanging/mid-height obstacle points (e.g. 0.10..0.55m walls or lab table edges)
        # that aren't under a recognized TUNNEL roof as OBSTACLE, setting physical wall elevation AND
        # syncing into proj so re-opening auto_terrain.surf.npz in the WebUI Editor preserves them!
        h, w = tmap.terrain.shape
        ox, oy = float(tmap.origin[0]), float(tmap.origin[1])
        res = float(tmap.resolution)
        mid_pts = pts[(pts[:, 2] >= z_floor + max(0.10, obs_z_min_m)) & (pts[:, 2] <= z_floor + 0.55)]
        if len(mid_pts) > 0:
            cc = np.floor((mid_pts[:, 0] - ox) / res).astype(np.int64)
            rr = np.floor((mid_pts[:, 1] - oy) / res).astype(np.int64)
            inb = (cc >= 0) & (cc < w) & (rr >= 0) & (rr < h)
            counts = np.zeros((h, w), dtype=np.int32)
            z_max_cell = np.full((h, w), -np.inf, dtype=np.float32)
            np.add.at(counts, (rr[inb], cc[inb]), 1)
            np.maximum.at(z_max_cell, (rr[inb], cc[inb]), mid_pts[inb, 2].astype(np.float32))
            wall_hits = (counts >= 2) & (tmap.terrain != TUNNEL)
            if wall_hits.any():
                tmap.terrain[wall_hits] = OBSTACLE
                if tmap.elevation is not None:
                    prev_z = np.nan_to_num(tmap.elevation[wall_hits], nan=float(z_floor))
                    tmap.elevation[wall_hits] = np.maximum(prev_z, z_max_cell[wall_hits])
                # Sync into proj.owner + proj.surf.z as a dedicated OBSTACLE patch
                if proj.owner is not None and proj.owner.shape == wall_hits.shape:
                    new_obs_pid = int(proj.owner.max()) + 1
                    proj.owner[wall_hits] = new_obs_pid
                    proj.surf.z[wall_hits] = np.maximum(
                        np.nan_to_num(proj.surf.z[wall_hits], nan=float(z_floor)),
                        z_max_cell[wall_hits],
                    )
                    proj.ann[new_obs_pid] = {'type': OBSTACLE, 'passable': False, 'dir': None}

    out_dir.mkdir(parents=True, exist_ok=True)
    surf_path = out_dir / 'auto_terrain.surf.npz'
    proj.save(surf_path)

    cfg = ExportConfig(
        tunnel_trigger_margin_m=tunnel_trigger_margin_m,
        speed_limits={'tunnel': 35, 'slope': 60, 'undulation': 50},
    )
    meta, zones = export_full(tmap, out_dir, cfg, source=str(pcd_path),
                              metadata={**rep, 'frame': 'map', 'auto_generated': True, 'z_floor_m': round(z_floor, 3)})
    # Ensure prior_low.pcd exists alongside terrain.bin (export_full already regenerates it when pcd_path != prior_low.pcd)
    prior_low = out_dir / 'prior_low.pcd'
    if not prior_low.is_file() or prior_low.stat().st_size < 100:
        written = write_prior_low_pcd_from_pcd(
            prior_low, pcd_path, z_min=z_floor + obs_z_min_m, z_max=z_floor + obs_z_max_m,
            target_tmap=tmap,
        )
        if written == 0:
            write_prior_low_pcd_from_terrain(prior_low, tmap)

    return {
        'ok': True,
        'z_floor_m': round(z_floor, 3),
        'width': int(tmap.width),
        'height': int(tmap.height),
        'resolution': float(tmap.resolution),
        'origin': [float(tmap.origin[0]), float(tmap.origin[1])],
        'flat_cells': int(np.count_nonzero(tmap.terrain == FLAT)),
        'obstacle_cells': int(np.count_nonzero(tmap.terrain == OBSTACLE)),
        'tunnel_cells': int(np.count_nonzero(tmap.terrain == TUNNEL)),
        'unknown_cells': int(np.count_nonzero(tmap.terrain == UNKNOWN)),
        'zones': len(zones),
        'surf_npz': str(surf_path),
        'terrain_bin': str(out_dir / 'terrain.bin'),
        'prior_low_pcd': str(prior_low),
        'meta': meta,
    }
