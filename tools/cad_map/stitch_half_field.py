#!/usr/bin/env python3
"""180-degree center-symmetric half-field stitcher for low-band prior maps.

Rotates strictly field-internal low-band points (z in [z_min, z_max]) by 180 deg
around the field center (length/2, width/2) and merges with voxel downsampling.
"""
import argparse
import sys
from pathlib import Path

import numpy as np

_REPO = Path(__file__).resolve().parents[2]
_NAV_TERRAIN_SRC = _REPO / 'src' / 'navigation' / 'nav_terrain'
if str(_NAV_TERRAIN_SRC) not in sys.path:
    sys.path.insert(0, str(_NAV_TERRAIN_SRC))

from nav_terrain.point_cloud import read_pcd
from cad_map_builder import voxel_downsample, write_pcd_binary


def stitch_half_field(pts: np.ndarray, length_m: float, width_m: float,
                      z_min: float = 0.08, z_max: float = 1.00,
                      margin_m: float = 0.30, voxel_m: float = 0.05,
                      center_x: float | None = None, center_y: float | None = None) -> np.ndarray:
    cx = (0.5 * length_m) if center_x is None else float(center_x)
    cy = (0.5 * width_m) if center_y is None else float(center_y)
    xmin, xmax = cx - 0.5 * length_m - margin_m, cx + 0.5 * length_m + margin_m
    ymin, ymax = cy - 0.5 * width_m - margin_m, cy + 0.5 * width_m + margin_m
    mask = (
        np.all(np.isfinite(pts), axis=1)
        & (pts[:, 2] >= z_min) & (pts[:, 2] <= z_max)
        & (pts[:, 0] >= xmin) & (pts[:, 0] <= xmax)
        & (pts[:, 1] >= ymin) & (pts[:, 1] <= ymax)
    )
    low = pts[mask]
    if len(low) == 0:
        return low
    rot = low.copy()
    rot[:, 0] = 2.0 * cx - low[:, 0]
    rot[:, 1] = 2.0 * cy - low[:, 1]
    merged = np.vstack([low, rot])
    return voxel_downsample(merged, voxel_m)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--in-pcd', required=True, help='Input half-field PCD (self_field frame)')
    ap.add_argument('--out-pcd', required=True, help='Output full-field stitched PCD')
    ap.add_argument('--length', type=float, default=8.0, help='Arena length X (m): 8 for RMUL, 28 for RMUC')
    ap.add_argument('--width', type=float, default=12.0, help='Arena width Y (m): 12 for RMUL, 16 for RMUC')
    ap.add_argument('--center-x', type=float, default=None, help='Field symmetry center X (default: length/2)')
    ap.add_argument('--center-y', type=float, default=None, help='Field symmetry center Y (default: width/2)')
    ap.add_argument('--z-min', type=float, default=0.08)
    ap.add_argument('--z-max', type=float, default=1.00)
    ap.add_argument('--voxel', type=float, default=0.05)
    args = ap.parse_args()

    pts = read_pcd(args.in_pcd)
    stitched = stitch_half_field(
        pts, args.length, args.width, args.z_min, args.z_max,
        voxel_m=args.voxel, center_x=args.center_x, center_y=args.center_y,
    )
    if len(stitched) == 0:
        print(
            f'[stitch_half_field] ERROR: 0 points remained after ROI/Z filter '
            f'(in={len(pts)} pts, length={args.length}m, width={args.width}m, '
            f'z=[{args.z_min}, {args.z_max}]m)',
            file=sys.stderr,
        )
        sys.exit(1)
    write_pcd_binary(Path(args.out_pcd), stitched)
    print(f'[stitch_half_field] {len(pts)} -> {len(stitched)} pts -> {args.out_pcd}')


if __name__ == '__main__':
    main()
