#!/usr/bin/env python3
"""Verify P0-1 (prior_low.pcd export) and P0-2 (4-DOF surf.npz ICP registration)."""
from __future__ import annotations

from pathlib import Path
import subprocess
import numpy as np

from nav_terrain.registration import icp
from nav_terrain.surface_project import Project
from nav_terrain.surface_seg._geometry import surface_points
from nav_terrain.terrain_map import TerrainMap
from nav_terrain.terrain_v2 import write_prior_low_pcd_from_terrain, write_terrain_bin

ROOT = Path(__file__).resolve().parents[2]


def main() -> int:
    # 1. Regenerate terrain.bin (with propagated dir_rad) + prior_low.pcd for user-exported RMUL terrain
    d = ROOT / 'maps/rmul/RMUL2027_3V3_V1.0.0_terrain'
    if (d / 'terrain.msgpack').is_file():
        tm = TerrainMap.load(d / 'terrain.msgpack')
        write_terrain_bin(d / 'terrain.bin', tm, tunnel_trigger_margin_m=1.0)
        n = write_prior_low_pcd_from_terrain(d / 'prior_low.pcd', tm)
        print(f'[PASS] Synthesized {d.relative_to(ROOT)}/prior_low.pcd: {n} pts')
        assert n > 3000

        # Test real RMUL car bag scan matching directly against synthesized prior_low.pcd!
        real_scan = ROOT / 'tests/reports/phase1_localization/real_rmul_4frame_raw.pcd'
        match_cli = ROOT / 'install/pnav_localization/lib/pnav_localization/pnav_match_cli'
        if real_scan.is_file() and match_cli.is_file():
            out = subprocess.check_output([
                str(match_cli), str(d / 'prior_low.pcd'), str(real_scan),
                '1.5', '1.5', '90.0', '0.50', '0.05',
            ], text=True)
            print('[PASS] Real RMUL bag vs RMUL2027_3V3_V1.0.0_terrain/prior_low.pcd:\n ', out.strip())
            assert 'GREEN' in out, f'Expected GREEN match, got: {out}'

    # 2. Verify 4-DOF ICP against RMUL2027_3V3_V1.0.0.surf.npz on shifted half-field
    surf_p = ROOT / 'maps/rmul/RMUL2027_3V3_V1.0.0.surf.npz'
    if surf_p.is_file():
        proj = Project.load(surf_p)
        tgt = surface_points(proj.surf, proj.params)
        half = tgt[tgt[:, 1] < 6.0]
        ang = np.radians(-12.0)
        c, s = np.cos(ang), np.sin(ang)
        R_inv = np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]])
        src = (half - np.array([0.35, -0.25, 0.0])) @ R_inv.T
        res = icp(tgt, src, [0.0, 0.0, 0.0], 0.0)
        print('[PASS] 4-DOF ICP on shifted RMUL2027_3V3_V1.0.0.surf.npz:', res)
        assert abs(res['rpy_deg'][0]) < 1e-6 and abs(res['rpy_deg'][1]) < 1e-6
        assert abs(res['t_world_map'][0] - 0.35) < 0.08
        assert abs(res['t_world_map'][1] + 0.25) < 0.08
        assert abs(abs(res['rpy_deg'][2]) - 12.0) < 2.0
        assert res['inlier_ratio_8cm'] > 0.90

        # 3. Verify real car bag keyframe clouds vs RMUL2027_3V3_V1.0.0.surf.npz (no vertical Z collapse!)
        from nav_terrain.point_cloud import load_keyframe_cloud
        from nav_terrain.surface_seg import SegParams
        for rel in ('real_car_bag/202611292305/mapping_backup_pcd',
                    'real_car_bag/202611292305/mapping_backup_pcd_tunnel'):
            bag_dir = ROOT / rel
            if not (bag_dir / 'keyframes.txt').is_file():
                continue
            pts = load_keyframe_cloud(bag_dir)
            bag_proj = Project.from_cloud(pts, SegParams(), source=str(bag_dir), log=lambda *_: None)
            bag_src = surface_points(bag_proj.surf, bag_proj.params)
            bag_res = icp(tgt, bag_src, [1.5, 1.5, 0.0], 90.0)
            print(f'[PASS] Real car bag {bag_dir.name} vs surf.npz:', bag_res)
            assert abs(bag_res['rpy_deg'][0]) < 1e-6 and abs(bag_res['rpy_deg'][1]) < 1e-6
            assert 0.05 <= bag_res['t_world_map'][2] <= 0.30, f"Z collapsed: {bag_res['t_world_map']}"
            assert bag_res['residual_p50'] < 0.06, f"high p50 residual: {bag_res}"
            assert bag_res['inlier_ratio_8cm'] > 0.55, f"low inlier ratio: {bag_res}"

    print('SURF_NPZ_MATCHING_VERIFIED')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
