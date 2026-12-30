#!/usr/bin/env python3
"""Build unified v2 CAD prior assets from an official STEP/STL/NPZ field model.

Outputs in --out directory (all in unified self-view field frame):
  - prior_low.pcd      : binary XYZ+intensity low-band field cloud (z in [z_min, z_max], voxel 5cm)
  - field.stl          : binary STL mesh in metres (20ms loading for light sim & WebUI)
  - terrain.bin        : compact v2 2.5D grid for C++ sentry_nav_core (z_ground, clearance, label, dir, tunnel_trigger)
  - terrain.msgpack    : TerrainMap for WebUI terrain editor
  - terrain.json       : metadata & tunnel summary
  - terrain.png        : visual label preview

Usage:
  ~/.venvs/nav-terrain/bin/python tools/cad_map/cad_map_builder.py \
      --mesh maps/field_models/RMUL2027_3V3_V1.0.0.step \
      --out maps/cad_rmul
"""
import argparse
import math
import struct
import sys
from pathlib import Path

import numpy as np

# Ensure nav_terrain package is importable even outside colcon-sourced venv
_REPO = Path(__file__).resolve().parents[2]
_NAV_TERRAIN_SRC = _REPO / 'src' / 'navigation' / 'nav_terrain'
if str(_NAV_TERRAIN_SRC) not in sys.path:
    sys.path.insert(0, str(_NAV_TERRAIN_SRC))

from nav_terrain.mesh_io import load_mesh
from nav_terrain.surface_seg import SegParams, mesh_surface
from nav_terrain.terrain_map import (
    FLAT, OBSTACLE, SLOPE, TUNNEL, UNKNOWN, TerrainMap, encode_angle,
)
from nav_terrain.terrain_v2 import export_v2


def sample_surface(tri: np.ndarray, spacing: float, rng: np.random.Generator) -> np.ndarray:
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    total = float(area.sum())
    if total <= 0.0:
        return np.zeros((0, 3), dtype=np.float64)
    n = max(1, int(total / (spacing ** 2)))
    idx = rng.choice(len(tri), n, p=area / total)
    u, v = rng.random(n), rng.random(n)
    flip = (u + v) > 1.0
    u[flip], v[flip] = 1.0 - u[flip], 1.0 - v[flip]
    return a[idx] + u[:, None] * (b[idx] - a[idx]) + v[:, None] * (c[idx] - a[idx])


def voxel_downsample(pts: np.ndarray, voxel: float) -> np.ndarray:
    if len(pts) == 0:
        return pts
    keys = np.floor(pts / voxel).astype(np.int64)
    _, inv = np.unique(keys, axis=0, return_inverse=True)
    inv = inv.ravel()
    cnt = np.bincount(inv)
    return np.stack([np.bincount(inv, pts[:, i]) / cnt for i in range(3)], axis=1)


def write_pcd_binary(path: Path, pts: np.ndarray) -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    n = len(pts)
    hdr = (
        '# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n'
        f'COUNT 1 1 1 1\nWIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n'
    )
    arr = np.zeros((n, 4), dtype=np.float32)
    if n > 0:
        arr[:, :3] = pts.astype(np.float32)
        arr[:, 3] = 1.0
    tmp = path.with_suffix(path.suffix + '.tmp')
    with open(tmp, 'wb') as f:
        f.write(hdr.encode('ascii'))
        f.write(arr.tobytes())
        f.flush()
    tmp.replace(path)


def write_binary_stl(path: Path, tri: np.ndarray) -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    n = len(tri)
    v0, v1, v2 = tri[:, 0], tri[:, 1], tri[:, 2]
    normals = np.cross(v1 - v0, v2 - v0)
    norms = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.divide(normals, norms, out=np.zeros_like(normals), where=norms > 1e-12)
    rec = np.zeros(n, dtype=[('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    rec['n'] = normals.astype(np.float32)
    rec['v'] = tri.astype(np.float32)
    header = b'pnav field binary STL (metres, self_field frame)'.ljust(80, b'\x00')
    tmp = path.with_suffix(path.suffix + '.tmp')
    with open(tmp, 'wb') as f:
        f.write(header)
        f.write(struct.pack('<I', n))
        f.write(rec.tobytes())
        f.flush()
    tmp.replace(path)


def build_auto_terrain_map(tri: np.ndarray, resolution: float = 0.05, min_clear: float = 0.20,
                           max_passable_slope_deg: float = 22.0, max_step_z: float = 0.14,
                           arena_bounds=None) -> TerrainMap:
    """Derive a clean initial 2.5D TerrainMap directly from mesh with fixed 250mm tunnel clearance."""
    params = SegParams(resolution=resolution, min_clear=min_clear, roof_height=1.0)
    surf = mesh_surface(tri, params, log=print)
    z = surf.z.astype(np.float32)
    cl = surf.clearance.astype(np.float32)
    gx, gy = surf.gx.astype(np.float32), surf.gy.astype(np.float32)
    h, w = z.shape

    terrain = np.full((h, w), UNKNOWN, dtype=np.uint8)
    direction = np.zeros((h, w), dtype=np.uint8)

    valid = np.isfinite(z)
    slope_rad = np.arctan(np.hypot(np.nan_to_num(gx), np.nan_to_num(gy)))
    slope_deg = np.degrees(slope_rad)

    # Interior mask (exclude hollow perimeter fence boxes outside arena interior)
    ox, oy = float(surf.origin[0]), float(surf.origin[1])
    xs_grid = ox + (np.arange(w) + 0.5) * resolution
    ys_grid = oy + (np.arange(h) + 0.5) * resolution
    XX, YY = np.meshgrid(xs_grid, ys_grid)
    if arena_bounds is not None:
        xmin, xmax, ymin, ymax = arena_bounds
        inside_arena = (XX >= xmin) & (XX <= xmax) & (YY >= ymin) & (YY <= ymax)
    else:
        inside_arena = np.ones((h, w), dtype=bool)

    terrain[valid] = FLAT

    # Covered low-clearance passages inside the arena (e.g. 0.25m tunnels; hollow walls outside are obstacles)
    is_tunnel = valid & inside_arena & np.isfinite(cl) & (cl >= min_clear) & (cl < 0.36)
    # Slopes: passable incline between 4 deg and max_passable_slope_deg
    is_slope = valid & inside_arena & (~is_tunnel) & (slope_deg >= 4.0) & (slope_deg <= max_passable_slope_deg)

    # Height-continuous reachability for elevated decks (e.g. RMUC ramped central highland / spawn deck):
    # A flat cell with z > max_step_z is still passable FLAT if connected to base ground (z <= max_step_z)
    # or a passable SLOPE/TUNNEL via steps |dz| <= max_step_z; sheer vertical walls / un-ramped podiums
    # (like RMUL 200mm highlands) remain OBSTACLE!
    cand_passable = valid & inside_arena & (slope_deg <= max_passable_slope_deg) & (~(np.isfinite(cl) & (cl < min_clear)))
    base_floor_z = float(np.nanpercentile(z[cand_passable], 5.0)) if cand_passable.any() else 0.0
    reachable = cand_passable & ((z <= base_floor_z + max_step_z) | is_slope | is_tunnel)
    from collections import deque
    q = deque(zip(*np.nonzero(reachable)))
    while q:
        r, c = q.popleft()
        zc = float(z[r, c])
        for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            nr, nc = r + dr, c + dc
            if 0 <= nr < h and 0 <= nc < w and cand_passable[nr, nc] and not reachable[nr, nc]:
                if abs(float(z[nr, nc]) - zc) <= max_step_z:
                    reachable[nr, nc] = True
                    q.append((nr, nc))

    # Steep faces, unreachable elevated walls/podiums, hollow walls outside arena, or impassably low headroom
    is_wall = valid & (~is_tunnel) & (~is_slope) & (
        (~inside_arena)
        | (slope_deg > max_passable_slope_deg)
        | (~reachable)
        | (np.isfinite(cl) & (cl < min_clear))
    )

    terrain[is_wall] = OBSTACLE
    terrain[is_slope] = SLOPE
    terrain[is_tunnel] = TUNNEL

    # Encode uphill direction for slopes
    sy, sx = np.where(is_slope)
    for r, c in zip(sy, sx):
        ang = math.atan2(float(gy[r, c]), float(gx[r, c]))
        direction[r, c] = encode_angle(ang)

    # Estimate principal tunnel axis per connected tunnel component
    from scipy import ndimage
    labeled, ncomp = ndimage.label(is_tunnel)
    for cid in range(1, ncomp + 1):
        ys, xs = np.where(labeled == cid)
        if len(xs) < 4:
            continue
        pts = np.column_stack([xs.astype(float), ys.astype(float)])
        pts -= pts.mean(axis=0)
        cov = pts.T @ pts
        eigvals, eigvecs = np.linalg.eigh(cov)
        axis = eigvecs[:, -1]  # dominant axis (dx, dy)
        ang = math.atan2(float(axis[1]), float(axis[0]))
        code = encode_angle(ang)
        direction[labeled == cid] = code

    return TerrainMap(
        terrain=terrain,
        direction=direction,
        resolution=float(resolution),
        origin=(float(surf.origin[0]), float(surf.origin[1])),
        elevation=z,
        clearance=cl,
        extra={'frame': 'self_field', 'min_clear': float(min_clear)},
    )


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--mesh', required=True, help='Path to .step / .stl / .npz field model')
    ap.add_argument('--out', required=True, help='Output map directory (e.g. maps/cad_rmul)')
    ap.add_argument('--step-offset-mm', type=float, nargs=3, default=None,
                    help='STEP coordinate offset in mm (auto-detected for RMUL2027/RMUC2027 if omitted)')
    ap.add_argument('--spacing', type=float, default=0.02, help='Surface sampling spacing (m)')
    ap.add_argument('--voxel', type=float, default=0.05, help='Prior PCD voxel size (m)')
    ap.add_argument('--z-min', type=float, default=0.05, help='Low-band prior cloud min z (m)')
    ap.add_argument('--z-max', type=float, default=1.20, help='Low-band prior cloud max z (m)')
    ap.add_argument('--terrain-res', type=float, default=0.05, help='2.5D terrain grid resolution (m)')
    ap.add_argument('--min-clear', type=float, default=0.20, help='Min tunnel headroom (m), < 0.25m')
    ap.add_argument('--tunnel-margin', type=float, default=1.0, help='Tunnel trigger dilation (m)')
    args = ap.parse_args()

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    mesh_path = Path(args.mesh)
    is_rmul_step = mesh_path.suffix.lower() in ('.step', '.stp') and mesh_path.stem.casefold() == 'rmul2027_3v3_v1.0.0'
    is_rmuc_step = mesh_path.suffix.lower() in ('.step', '.stp') and mesh_path.stem.casefold() == 'rmuc2027_v1.0.0'
    if args.step_offset_mm is not None:
        offset_mm = tuple(args.step_offset_mm)
    elif is_rmul_step:
        # 3v3 (RMUL): 己方视角左下角（补给区转角）为原点，+X 沿 8m 短边向右翼，+Y 沿 12m 长边向敌方
        offset_mm = (6000.0, 0.0, -4000.0)
    elif is_rmuc_step:
        offset_mm = (0.0, 1624.3, -1941.0)
    else:
        offset_mm = (0.0, 0.0, 0.0)

    tri = load_mesh(args.mesh, step_offset_mm=offset_mm)
    if is_rmul_step:
        tri = np.stack([tri[..., 2], -tri[..., 0], -tri[..., 1]], axis=-1)  # det=+1: [0,8]x[0,12]
    print(f'[cad_map_builder] Loaded {len(tri)} triangles, bbox '
          f'x=[{tri[:,:,0].min():.2f},{tri[:,:,0].max():.2f}] '
          f'y=[{tri[:,:,1].min():.2f},{tri[:,:,1].max():.2f}] '
          f'z=[{tri[:,:,2].min():.2f},{tri[:,:,2].max():.2f}]')

    # 1. Binary STL for fast sim/WebUI loading
    write_binary_stl(out / 'field.stl', tri)

    # 2. Unified 2.5D terrain package (fixing 250mm tunnel floor extraction & multi-elevation decks!)
    if is_rmul_step:
        arena_bounds = (0.02, 7.98, 0.02, 11.98)
    elif is_rmuc_step:
        # RMUC 2027 is 28.0 x 16.0 m; clip perimeter fence skirt cleanly regardless of centered vs corner offset
        x_lo, x_hi = float(tri[:, :, 0].min()), float(tri[:, :, 0].max())
        y_lo, y_hi = float(tri[:, :, 1].min()), float(tri[:, :, 1].max())
        cx, cy = 0.5 * (x_lo + x_hi), 0.5 * (y_lo + y_hi)
        arena_bounds = (cx - 13.98, cx + 13.98, cy - 7.98, cy + 7.98)
    else:
        arena_bounds = None
    tmap = build_auto_terrain_map(tri, resolution=args.terrain_res, min_clear=args.min_clear,
                                  arena_bounds=arena_bounds)

    # 3. Low-band prior point cloud (adapts upper Z cap to max passable deck height on multi-elevation arenas!)
    passable_mask = np.isin(tmap.terrain, [FLAT, SLOPE, TUNNEL]) & np.isfinite(tmap.elevation)
    max_passable_z = float(tmap.elevation[passable_mask].max()) if passable_mask.any() else 0.0
    eff_z_max = max(args.z_max, max_passable_z + args.z_max)
    pts_all = sample_surface(tri, args.spacing, np.random.default_rng(42))
    pts_low = pts_all[(pts_all[:, 2] >= args.z_min) & (pts_all[:, 2] <= eff_z_max)]
    pts_low = voxel_downsample(pts_low, args.voxel)
    write_pcd_binary(out / 'prior_low.pcd', pts_low)
    print(f'[cad_map_builder] Wrote prior_low.pcd: {len(pts_low)} pts (z in [{args.z_min}, {eff_z_max:.2f}])')

    meta = export_v2(
        tmap, out, source=str(args.mesh),
        tunnel_trigger_margin_m=args.tunnel_margin,
        extra_meta={'prior_cloud': 'prior_low.pcd', 'field_stl': 'field.stl'},
    )
    print(f'[cad_map_builder] Exported terrain.bin: {meta["width"]}x{meta["height"]} @ {meta["resolution"]}m '
          f'| flat={meta["flat_cells"]} wall={meta["obstacle_cells"]} slope={meta["slope_cells"]} '
          f'tunnel={meta["tunnel_cells"]} (trigger={meta["tunnel_trigger_cells"]})')


if __name__ == '__main__':
    main()
