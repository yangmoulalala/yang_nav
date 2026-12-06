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
import struct

import numpy as np
from scipy import ndimage

from nav_terrain.terrain_map import (
    FLAT, OBSTACLE, SLOPE, TUNNEL, UNKNOWN, LABELS, TerrainMap, decode_angle,
)

MAGIC = b'PNAVTRN2'
HEADER_STRUCT = struct.Struct('<8sIIIffff')

V2_COLORS = {
    0: (76, 175, 80),     # FLAT
    1: (244, 67, 54),     # OBSTACLE / WALL
    2: (255, 152, 0),     # SLOPE
    3: (255, 235, 59),    # STEP_L1
    4: (156, 39, 176),    # STEP_L2
    5: (0, 188, 212),     # FLY_SLOPE
    6: (0, 242, 255),     # STEP_HIGH
    7: (63, 81, 181),     # TUNNEL
    8: (233, 30, 99),     # UNDULATION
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


def write_prior_low_pcd_from_mesh(
    path: Path,
    mesh_path: Path,
    *,
    z_min: float = 0.05,
    z_max: float = 1.20,
    spacing: float = 0.02,
    voxel: float = 0.05,
    step_offset_mm=None,
) -> int:
    """Sample a 3D STEP/STL/NPZ field mesh directly into a low-band prior_low.pcd.

    Unlike label-based synthesis, this preserves ALL true 3D geometry (fortresses,
    steps, slopes, walls, and tunnel facades) for accurate LiDAR localization matching.
    """
    from nav_terrain.mesh_io import STEP_SUFFIXES, load_mesh

    mesh_path = Path(mesh_path)
    suffix = mesh_path.suffix.lower()
    is_rmul_step = suffix in STEP_SUFFIXES and mesh_path.stem.casefold() == 'rmul2027_3v3_v1.0.0'
    is_rmuc_step = suffix in STEP_SUFFIXES and mesh_path.stem.casefold() == 'rmuc2027_v1.0.0'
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
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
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
    pts = pts[(pts[:, 2] >= z_min) & (pts[:, 2] <= z_max)]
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
    obs = (label == OBSTACLE)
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
        'flat_cells': int(np.count_nonzero(label == FLAT)),
        'unknown_cells': int(np.count_nonzero(label == UNKNOWN)),
        'labels': {str(k): v for k, v in LABELS.items()},
    }


def read_terrain_bin(path: Path) -> dict:
    """Read terrain.bin back into numpy arrays (used in Python tests and light_sim)."""
    raw = Path(path).read_bytes()
    magic, version, w, h, res, ox, oy, margin = HEADER_STRUCT.unpack_from(raw, 0)
    if magic != MAGIC or version != 2:
        raise ValueError(f'Invalid terrain.bin header: magic={magic!r}, version={version}')
    n = w * h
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
    (out / 'terrain.json').write_text(json.dumps(meta, indent=2, ensure_ascii=False))
    preview = np.zeros((tmap.height, tmap.width, 3), dtype=np.uint8)
    for k, rgb in V2_COLORS.items():
        preview[tmap.terrain == k] = rgb
    write_png(out / 'terrain.png', preview)
    return meta
