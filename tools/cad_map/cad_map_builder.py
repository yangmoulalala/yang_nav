#!/usr/bin/env python3
"""Build unified v2 CAD prior assets from STEP/STL/BLEND/GLB/OBJ/DAE/NPZ field models.

Outputs in --out directory (all in unified self-view field frame):
  - field.stl           : binary STL mesh in metres (with optional synthetic perimeter guardrails)
  - map_full.pcd        : binary XYZ+intensity full 3D surface cloud (voxelized)
  - prior_low.pcd       : curved-terrain-aware low-band wall/structure cloud for pnav_localization
  - terrain.bin         : compact v2 2.5D grid for C++ sentry_nav_core (FLAT/OBSTACLE/SLOPE/TUNNEL/HARD_FORBIDDEN)
  - terrain.msgpack     : TerrainMap for WebUI terrain editor
  - terrain.json        : metadata & tunnel/slope/hard-forbidden summary
  - terrain.png         : visual label preview
  - nav_map.*, speed_mask.*, direction_map.png, zones.yaml, ground_z.npz
  - annotation.surf.npz : editable Project snapshot for fine-tuning in WebUI Terrain Editor

Usage:
  python3 tools/cad_map/cad_map_builder.py \
      --mesh /home/yang/Downloads/RMUC2027_V1.1.0.blend \
      --out maps/rmuc/RMUC2027_V1.1.0_terrain \
      --add-perimeter-walls
"""
import argparse
from collections import deque
import math
import struct
import sys
from pathlib import Path

import numpy as np
from scipy import ndimage

# Ensure nav_terrain package is importable even outside colcon-sourced venv
_REPO = Path(__file__).resolve().parents[2]
_NAV_TERRAIN_SRC = _REPO / 'src' / 'navigation' / 'nav_terrain'
if str(_NAV_TERRAIN_SRC) not in sys.path:
    sys.path.insert(0, str(_NAV_TERRAIN_SRC))

from nav_terrain.mesh_io import STEP_SUFFIXES, add_perimeter_walls, load_mesh
from nav_terrain.surface_project import Project
from nav_terrain.surface_seg import SegParams, mesh_surface
from nav_terrain.terrain_export import ExportConfig, export as export_terrain_package
from nav_terrain.terrain_map import (
    FLAT, HARD_FORBIDDEN, OBSTACLE, SLOPE, TUNNEL, UNKNOWN, TerrainMap, encode_angle,
)
from nav_terrain.terrain_v2 import write_prior_low_pcd_from_mesh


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


def _transform_tris(tri: np.ndarray, rotate_z_deg: float = 0.0, translate=(0.0, 0.0, 0.0)) -> np.ndarray:
    out = np.asarray(tri, dtype=np.float64).copy()
    if abs(rotate_z_deg) > 1e-9:
        rad = math.radians(rotate_z_deg)
        c, s = math.cos(rad), math.sin(rad)
        x = out[..., 0].copy()
        y = out[..., 1].copy()
        out[..., 0] = c * x - s * y
        out[..., 1] = s * x + c * y
    tx, ty, tz = [float(v) for v in translate]
    if abs(tx) > 1e-9 or abs(ty) > 1e-9 or abs(tz) > 1e-9:
        out[..., 0] += tx
        out[..., 1] += ty
        out[..., 2] += tz
    return out


def _detect_wave_undulation(
    z: np.ndarray,
    gx: np.ndarray,
    gy: np.ndarray,
    valid: np.ndarray,
    slope_deg: np.ndarray,
    resolution: float,
    max_slope_deg: float,
    min_wave_slope_deg: float = 7.0,
    window_m: float = 0.50,
    min_area_m2: float = 0.25,
) -> np.ndarray:
    """Detect oscillating undulating/wave roads where opposite slopes alternate within window_m.

    Smooth ramps, arched floors (< 4 deg), and hexagonal fortress ramps (60 deg corners,
    >= 1.2 m between opposing faces) do NOT trigger opposing-gradient reversals within 0.50 m.
    """
    h, w = z.shape
    g_thresh = math.tan(math.radians(min_wave_slope_deg))
    # Only consider moderate non-wall slopes when checking for wave oscillation
    moder = valid & (slope_deg <= max_slope_deg + 10.0)
    gx_m = np.where(moder, np.nan_to_num(gx, nan=0.0), 0.0)
    gy_m = np.where(moder, np.nan_to_num(gy, nan=0.0), 0.0)
    win = max(3, int(round(window_m / resolution)))
    if win % 2 == 0:
        win += 1

    gx_max = ndimage.maximum_filter(gx_m, size=win)
    gx_min = ndimage.minimum_filter(gx_m, size=win)
    gy_max = ndimage.maximum_filter(gy_m, size=win)
    gy_min = ndimage.minimum_filter(gy_m, size=win)
    z_clean = np.where(moder, z, np.nan)
    z_max = ndimage.maximum_filter(np.where(moder, z_clean, -1e6), size=win)
    z_min = ndimage.minimum_filter(np.where(moder, z_clean, 1e6), size=win)

    opp_x = (gx_max > g_thresh) & (gx_min < -g_thresh)
    opp_y = (gy_max > g_thresh) & (gy_min < -g_thresh)
    raw_wave = moder & (opp_x | opp_y) & ((z_max - z_min) >= 0.035)
    if not raw_wave.any():
        return np.zeros((h, w), dtype=bool)

    # Filter out tiny isolated mesh artifacts; require contiguous undulating patch area >= min_area_m2
    min_cells = max(6, int(round(min_area_m2 / (resolution * resolution))))
    labeled, ncomp = ndimage.label(raw_wave)
    out = np.zeros((h, w), dtype=bool)
    for cid in range(1, ncomp + 1):
        comp = (labeled == cid)
        if int(np.count_nonzero(comp)) >= min_cells:
            out |= comp
    return out


def build_auto_terrain_map(
    tri: np.ndarray,
    resolution: float = 0.05,
    min_clear: float = 0.20,
    min_slope_deg: float = 5.0,
    max_passable_slope_deg: float = 24.0,
    max_step_z: float = 0.07,
    wall_min_height: float = 0.35,
    cliff_drop_m: float = 0.16,
    allow_steps: bool = False,
    allow_undulation: bool = False,
    arena_bounds=None,
) -> tuple[TerrainMap, object]:
    """Derive a clean 2.5D TerrainMap directly from mesh with HARD_FORBIDDEN semantics.

    Labeling policy:
      - FLAT (0): smooth reachable ground (including gently arched RMUC floor and fortress flat top)
      - SLOPE (2): smooth passable ramps & fortress ramps (incline in [min_slope_deg, max_passable_slope_deg])
      - TUNNEL (7): covered low-clearance passages (clearance in [min_clear, 0.36) m)
      - OBSTACLE (1): tall physical vertical walls & perimeter guardrails (ray-clearable if moved)
      - HARD_FORBIDDEN (9): steps, un-ramped elevated ledges/podiums, wave/undulation strips,
                            and unguarded cliff drops >= cliff_drop_m (NEVER cleared by LiDAR rays)
    """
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

    ox, oy = float(surf.origin[0]), float(surf.origin[1])
    xs_grid = ox + (np.arange(w) + 0.5) * resolution
    ys_grid = oy + (np.arange(h) + 0.5) * resolution
    XX, YY = np.meshgrid(xs_grid, ys_grid)
    if arena_bounds is not None:
        xmin, xmax, ymin, ymax = arena_bounds
        inside_arena = (XX >= xmin) & (XX <= xmax) & (YY >= ymin) & (YY <= ymax)
    else:
        inside_arena = np.ones((h, w), dtype=bool)

    # 1. Detect wave/undulation strips (blocked as HARD_FORBIDDEN when not allow_undulation)
    is_wave = (
        np.zeros((h, w), dtype=bool)
        if allow_undulation
        else _detect_wave_undulation(
            z, gx, gy, valid & inside_arena, slope_deg, resolution, max_passable_slope_deg
        )
    )

    # 2. Covered low-clearance passages inside the arena (e.g. 0.25 m tunnels)
    is_tunnel = (
        valid & inside_arena & (~is_wave)
        & np.isfinite(cl) & (cl >= min_clear) & (cl < 0.36)
    )
    # 3. Smooth slopes (ramps & fortress faces)
    is_slope_cand = (
        valid & inside_arena & (~is_tunnel) & (~is_wave)
        & (slope_deg >= min_slope_deg) & (slope_deg <= max_passable_slope_deg)
    )

    # 4. Height-continuous reachability from main ground floor
    # Smooth ramps & arched floors have per-cell |dz| <= max_step_z (at res=0.05m, 24 deg => 0.022m/cell).
    # Abrupt steps (>= 0.08m riser) break reachability unless allow_steps is True.
    eff_step_z = 0.24 if allow_steps else max_step_z
    cand_passable = (
        valid & inside_arena & (~is_wave)
        & (slope_deg <= max_passable_slope_deg)
        & (~(np.isfinite(cl) & (cl < min_clear)))
    )
    base_floor_z = float(np.nanpercentile(z[cand_passable], 10.0)) if cand_passable.any() else 0.0
    # Seed from largest connected low-elevation smooth floor component
    low_seed = cand_passable & (z <= base_floor_z + max(0.12, eff_step_z)) & (~is_slope_cand)
    if low_seed.any():
        lbl_s, n_s = ndimage.label(low_seed)
        sizes = ndimage.sum(low_seed, lbl_s, range(1, n_s + 1))
        # Keep all substantial base components (>= 5% of largest) so symmetric sides both seed cleanly
        max_sz = float(np.max(sizes))
        seed = np.zeros((h, w), dtype=bool)
        for idx_c, sz in enumerate(sizes, start=1):
            if sz >= max(16.0, 0.05 * max_sz):
                seed |= (lbl_s == idx_c)
    else:
        seed = cand_passable & (z <= base_floor_z + 0.15)

    reachable = seed.copy()
    q = deque(zip(*np.nonzero(reachable)))
    while q:
        r, c = q.popleft()
        zc = float(z[r, c])
        for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            nr, nc = r + dr, c + dc
            if 0 <= nr < h and 0 <= nc < w and cand_passable[nr, nc] and not reachable[nr, nc]:
                if abs(float(z[nr, nc]) - zc) <= eff_step_z:
                    reachable[nr, nc] = True
                    q.append((nr, nc))

    is_tunnel = is_tunnel & reachable
    is_slope = is_slope_cand & reachable
    is_flat = reachable & (~is_tunnel) & (~is_slope)
    passable = is_flat | is_slope | is_tunnel

    # 5. Classify non-passable cells into physical walls (OBSTACLE) vs terrain hazards (HARD_FORBIDDEN)
    non_pass = valid & (~passable)
    z_near_pass = np.full((h, w), base_floor_z, dtype=np.float32)
    if passable.any():
        _, (ir, ic) = ndimage.distance_transform_edt(~passable, return_indices=True)
        z_near_pass = z[ir, ic]
    rel_h = z - z_near_pass

    # Physical walls: perimeter guardrails (~inside_arena) OR tall physical walls (rel_h >= wall_min_height,
    # which physically block LiDAR rays and can be ray-cleared if removed/moved).
    # Hard forbidden: wave/undulation strips, unreachable low steps/curbs/podiums (< wall_min_height, which
    # LiDAR rays at 0.35-0.45 m height can shoot right over!), and unguarded cliff drops.
    is_low_step_or_podium = non_pass & inside_arena & (~is_wave) & (rel_h < wall_min_height)
    is_hard = valid & inside_arena & (is_wave | is_low_step_or_podium)

    # Also mark unguarded cliff drop edges (>= cliff_drop_m below an adjacent higher passable cell
    # without a protective barrier rising above the upper deck) as HARD_FORBIDDEN
    if passable.any() and cliff_drop_m > 0.0:
        z_pass_max = ndimage.maximum_filter(np.where(passable, z, -1e6), size=3)
        near_pass = ndimage.binary_dilation(passable, iterations=1)
        # Non-passable drop cell adjacent to elevated passable deck (lower than deck - cliff_drop_m)
        is_cliff_drop = non_pass & inside_arena & near_pass & ((z_pass_max - z) >= cliff_drop_m)
        is_hard |= is_cliff_drop

    is_wall = non_pass & (~is_hard)

    terrain[is_flat] = FLAT
    terrain[is_wall] = OBSTACLE
    terrain[is_hard] = HARD_FORBIDDEN
    terrain[is_slope] = SLOPE
    terrain[is_tunnel] = TUNNEL

    # 6. Encode smooth uphill direction for slopes
    sy, sx = np.where(is_slope)
    for r, c in zip(sy, sx):
        ang = math.atan2(float(gy[r, c]), float(gx[r, c]))
        direction[r, c] = encode_angle(ang)

    # 7. Estimate principal tunnel axis per connected tunnel component
    labeled, ncomp = ndimage.label(is_tunnel)
    for cid in range(1, ncomp + 1):
        ys, xs = np.where(labeled == cid)
        if len(xs) < 4:
            continue
        pts = np.column_stack([xs.astype(float), ys.astype(float)])
        pts -= pts.mean(axis=0)
        cov = pts.T @ pts
        _, eigvecs = np.linalg.eigh(cov)
        axis = eigvecs[:, -1]
        ang = math.atan2(float(axis[1]), float(axis[0]))
        direction[labeled == cid] = encode_angle(ang)

    tmap = TerrainMap(
        terrain=terrain,
        direction=direction,
        resolution=float(resolution),
        origin=(float(surf.origin[0]), float(surf.origin[1])),
        elevation=z,
        clearance=cl,
        extra={
            'frame': 'self_field',
            'min_clear': float(min_clear),
            'allow_steps': bool(allow_steps),
            'allow_undulation': bool(allow_undulation),
        },
    )
    return tmap, surf


def _estimate_perimeter_z_base(tri: np.ndarray, bounds) -> float:
    xmin, xmax, ymin, ymax = bounds
    v = tri.reshape(-1, 3)
    edge = (
        (np.abs(v[:, 0] - xmin) < 0.25) | (np.abs(v[:, 0] - xmax) < 0.25)
        | (np.abs(v[:, 1] - ymin) < 0.25) | (np.abs(v[:, 1] - ymax) < 0.25)
    )
    if np.count_nonzero(edge) >= 30:
        return float(np.percentile(v[edge, 2], 5.0))
    return float(np.percentile(v[:, 2], 1.0))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--mesh', required=True, help='Path to .step/.stp/.blend/.glb/.stl/.obj/.dae/.npz field model')
    ap.add_argument('--out', required=True, help='Output map directory (e.g. maps/rmuc/RMUC2027_V1.1.0_terrain)')
    ap.add_argument('--step-offset-mm', type=float, nargs=3, default=None,
                    help='STEP coordinate offset in mm (auto-detected for RMUL2027/RMUC2027 if omitted)')
    ap.add_argument('--rotate-z', type=float, default=0.0, help='CCW rotation around Z in degrees after loading')
    ap.add_argument('--translate', type=float, nargs=3, default=(0.0, 0.0, 0.0),
                    help='Translation (tx ty tz) in metres applied after --rotate-z')
    ap.add_argument('--arena-bounds', type=float, nargs=4, default=None, metavar=('XMIN', 'XMAX', 'YMIN', 'YMAX'),
                    help='Interior arena XY bounds in metres (optional)')
    ap.add_argument('--add-perimeter-walls', action='store_true',
                    help='Synthesize solid 4-sided perimeter guardrail walls around arena bounds')
    ap.add_argument('--wall-height', type=float, default=0.50, help='Synthetic perimeter wall height (m)')
    ap.add_argument('--wall-thickness', type=float, default=0.06, help='Synthetic perimeter wall thickness (m)')
    ap.add_argument('--wall-z-base', type=float, default=None, help='Synthetic perimeter wall base Z (m)')
    ap.add_argument('--allow-steps', action='store_true', help='Allow stepping up/down low steps (default: False)')
    ap.add_argument('--allow-undulation', action='store_true', help='Allow wave/undulating roads (default: False)')
    ap.add_argument('--min-slope-deg', type=float, default=5.0, help='Min angle (deg) to classify as SLOPE')
    ap.add_argument('--max-slope-deg', type=float, default=24.0, help='Max passable smooth slope angle (deg)')
    ap.add_argument('--max-step-z', type=float, default=0.07, help='Max continuous per-cell step jump (m)')
    ap.add_argument('--wall-min-height', type=float, default=0.35, help='Min height above ground for ray-clearable wall (m)')
    ap.add_argument('--cliff-drop-m', type=float, default=0.16, help='Unguarded cliff drop threshold (m)')
    ap.add_argument('--spacing', type=float, default=0.02, help='Surface sampling spacing (m)')
    ap.add_argument('--voxel', type=float, default=0.05, help='PCD voxel size (m)')
    ap.add_argument('--z-min', type=float, default=0.06, help='Low-band prior cloud min z relative to local ground (m)')
    ap.add_argument('--z-max', type=float, default=1.20, help='Low-band prior cloud max z relative to local ground (m)')
    ap.add_argument('--terrain-res', type=float, default=0.05, help='2.5D terrain grid resolution (m)')
    ap.add_argument('--min-clear', type=float, default=0.20, help='Min tunnel headroom (m), < 0.25m')
    ap.add_argument('--tunnel-margin', type=float, default=1.0, help='Tunnel trigger dilation (m)')
    ap.add_argument('--no-surf-project', action='store_true', help='Skip writing annotation.surf.npz')
    args = ap.parse_args()

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    mesh_path = Path(args.mesh)
    suf = mesh_path.suffix.lower()
    is_rmul_step = suf in STEP_SUFFIXES and mesh_path.stem.casefold() == 'rmul2027_3v3_v1.0.0'
    is_rmuc_step = suf in STEP_SUFFIXES and mesh_path.stem.casefold() == 'rmuc2027_v1.0.0'
    if args.step_offset_mm is not None:
        offset_mm = tuple(args.step_offset_mm)
    elif is_rmul_step:
        offset_mm = (6000.0, 0.0, -4000.0)
    elif is_rmuc_step:
        offset_mm = (0.0, 1624.3, -1941.0)
    else:
        offset_mm = (0.0, 0.0, 0.0)

    tri = load_mesh(args.mesh, step_offset_mm=offset_mm)
    if is_rmul_step:
        tri = np.stack([tri[..., 2], -tri[..., 0], -tri[..., 1]], axis=-1)  # det=+1: [0,8]x[0,12]
    tri = _transform_tris(tri, rotate_z_deg=args.rotate_z, translate=args.translate)

    x_lo, x_hi = float(tri[:, :, 0].min()), float(tri[:, :, 0].max())
    y_lo, y_hi = float(tri[:, :, 1].min()), float(tri[:, :, 1].max())
    if args.arena_bounds is not None:
        arena_bounds = tuple(float(v) for v in args.arena_bounds)
    elif is_rmul_step:
        arena_bounds = (0.02, 7.98, 0.02, 11.98)
    elif is_rmuc_step:
        cx, cy = 0.5 * (x_lo + x_hi), 0.5 * (y_lo + y_hi)
        arena_bounds = (cx - 13.98, cx + 13.98, cy - 7.98, cy + 7.98)
    else:
        arena_bounds = (x_lo + 0.02, x_hi - 0.02, y_lo + 0.02, y_hi - 0.02)

    if args.add_perimeter_walls:
        z_base = args.wall_z_base if args.wall_z_base is not None else _estimate_perimeter_z_base(tri, arena_bounds)
        tri = add_perimeter_walls(
            tri,
            bounds=arena_bounds,
            wall_height=args.wall_height,
            wall_thickness=args.wall_thickness,
            z_base=z_base,
        )
        print(f'[cad_map_builder] Added 4 perimeter walls around {arena_bounds} '
              f'(z_base={z_base:.3f}m, height={args.wall_height:.2f}m, thick={args.wall_thickness:.2f}m)')

    print(f'[cad_map_builder] Loaded {len(tri)} triangles, bbox '
          f'x=[{tri[:,:,0].min():.2f},{tri[:,:,0].max():.2f}] '
          f'y=[{tri[:,:,1].min():.2f},{tri[:,:,1].max():.2f}] '
          f'z=[{tri[:,:,2].min():.2f},{tri[:,:,2].max():.2f}]')

    # 1. Binary STL for fast sim/WebUI loading and consistent downstream prior generation
    field_stl = out / 'field.stl'
    write_binary_stl(field_stl, tri)

    # 2. Full 3D sampled cloud for 3D preview & inspection
    pts_all = sample_surface(tri, args.spacing, np.random.default_rng(42))
    pts_full = voxel_downsample(pts_all, args.voxel)
    write_pcd_binary(out / 'map_full.pcd', pts_full)

    # 3. Unified 2.5D terrain map with FLAT / SLOPE / TUNNEL / OBSTACLE / HARD_FORBIDDEN
    tmap, surf = build_auto_terrain_map(
        tri,
        resolution=args.terrain_res,
        min_clear=args.min_clear,
        min_slope_deg=args.min_slope_deg,
        max_passable_slope_deg=args.max_slope_deg,
        max_step_z=args.max_step_z,
        wall_min_height=args.wall_min_height,
        cliff_drop_m=args.cliff_drop_m,
        allow_steps=args.allow_steps,
        allow_undulation=args.allow_undulation,
        arena_bounds=arena_bounds,
    )

    # 4. Full unified export package (terrain.bin, terrain.msgpack, terrain.png, nav_map.*, zones.yaml, ground_z.npz)
    # Also writes prior_low.pcd from field.stl using curved-terrain-aware local ground subtraction.
    meta, _zones = export_terrain_package(
        tmap,
        out,
        ExportConfig(tunnel_trigger_margin_m=args.tunnel_margin),
        source=str(field_stl),
        metadata={
            'prior_cloud': 'prior_low.pcd',
            'full_cloud': 'map_full.pcd',
            'field_stl': 'field.stl',
            'original_source': str(mesh_path),
            'perimeter_walls_added': bool(args.add_perimeter_walls),
        },
    )

    # Ensure prior_low.pcd uses the requested z_min/z_max/spacing/voxel CLI parameters explicitly
    n_prior = write_prior_low_pcd_from_mesh(
        out / 'prior_low.pcd',
        field_stl,
        z_min=args.z_min,
        z_max=args.z_max,
        spacing=args.spacing,
        voxel=args.voxel,
        source_transform={'tx': 0.0, 'ty': 0.0, 'yaw_deg': 0.0},
        target_tmap=tmap,
    )
    print(f'[cad_map_builder] Wrote map_full.pcd ({len(pts_full)} pts) & prior_low.pcd ({n_prior} pts)')

    # 5. Editable Project snapshot for WebUI Terrain Editor (in unified map frame)
    if not args.no_surf_project:
        proj = Project.from_mesh(tri, SegParams(resolution=args.terrain_res, min_clear=args.min_clear),
                                 source=str(field_stl), frame='map')
        proj.save(out / 'annotation.surf.npz')

    lc = meta.get('label_cells', {})
    print(
        f'[cad_map_builder] Exported terrain.bin: {meta["size"][0]}x{meta["size"][1]} @ {meta["resolution"]}m '
        f'| flat={lc.get("flat", 0)} wall={lc.get("obstacle", 0)} '
        f'hard_forbidden={meta.get("hard_forbidden_cells", 0)} '
        f'slope={lc.get("slope", 0)} tunnel={lc.get("tunnel", 0)}'
    )


if __name__ == '__main__':
    main()
