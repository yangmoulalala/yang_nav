#!/usr/bin/env python3
"""Phase 1 real-bag localization verification against RMUL2027 STEP CAD low-band prior map.

Extracts real MID-360 scans from real_car_bag/202611292305/mapping_backup/bag (which has 85%
stadium ceiling outliers!), invokes the compiled C++ `pnav_match_cli` against
`maps/cad_rmul/prior_low.pcd`, and produces a 3-color matching overlay visual report.
"""
import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'src' / 'navigation' / 'nav_terrain'))
sys.path.insert(0, str(REPO / 'tools' / 'cad_map'))

from nav_terrain.point_cloud import read_pcd
from cad_map_builder import write_pcd_binary


def extract_leveled_frames_from_bag(bag_dir: Path, max_frames: int = 5):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id='mcap'),
        rosbag2_py.ConverterOptions('', ''),
    )
    # Nominal MID-360 -> gimbal_nav rigid transform from URDF: R = Rz(pi) * Rx(-pi/12), t = [0.0558, -0.1636, 0.1366]
    a = -math.pi / 12.0
    Rx = np.array([[1, 0, 0], [0, math.cos(a), -math.sin(a)], [0, math.sin(a), math.cos(a)]])
    Rz = np.array([[-1, 0, 0], [0, -1, 0], [0, 0, 1]])
    R = Rz @ Rx
    t = np.array([0.0558, -0.1636, 0.1366], dtype=np.float64)

    frames = []
    while reader.has_next() and len(frames) < max_frames:
        topic, data, _ = reader.read_next()
        if topic == '/lidar/points':
            m = deserialize_message(data, PointCloud2)
            n = m.width * m.height
            raw = np.frombuffer(m.data, dtype=np.uint8).reshape(n, m.point_step)
            x = raw[:, 0:4].view(np.float32).ravel()
            y = raw[:, 4:8].view(np.float32).ravel()
            z = raw[:, 8:12].view(np.float32).ravel()
            pts = np.column_stack([x, y, z])
            pts = pts[np.all(np.isfinite(pts), axis=1)]
            frames.append((R @ pts.T).T + t)
    return np.vstack(frames) if frames else np.zeros((0, 3), dtype=np.float32)


def main():
    report_dir = REPO / 'tests' / 'reports' / 'phase1_localization'
    report_dir.mkdir(parents=True, exist_ok=True)

    prior_pcd = REPO / 'maps' / 'cad_rmul' / 'prior_low.pcd'
    bag_dir = REPO / 'real_car_bag' / '202611292305' / 'mapping_backup' / 'bag'
    if not prior_pcd.is_file() or not bag_dir.is_dir():
        print('[verify_rmul_localization] Missing RMUL prior_low.pcd or real_car_bag; skipping.')
        return 0

    scan = extract_leveled_frames_from_bag(bag_dir, max_frames=4)
    total_pts = len(scan)
    ceiling_pct = 100.0 * float(np.mean(scan[:, 2] > 1.2))
    print(f'[verify_rmul_localization] Extracted 4 real RMUL scans: {total_pts} pts (z>1.2m ceiling/high={ceiling_pct:.1f}%)')

    scan_pcd = report_dir / 'real_rmul_4frame_raw.pcd'
    write_pcd_binary(scan_pcd, scan)

    cli = REPO / 'install' / 'pnav_localization' / 'lib' / 'pnav_localization' / 'pnav_match_cli'
    # Try multiple start zones across the 8x12m RMUL self_field arena to find the true real-car starting corner
    best_line = ''
    best_inl = -1
    best_pose = (0.0, 0.0, 0.0)
    for hx, hy in [(1.5, 1.5), (6.5, 1.5), (1.5, 10.5), (6.5, 10.5), (4.0, 6.0)]:
        cmd = [str(cli), str(prior_pcd), str(scan_pcd), str(hx), str(hy), '90.0', '0.50', '0.05']
        out = subprocess.check_output(cmd, text=True).strip()
        print(f'  hint=({hx:4.1f},{hy:4.1f}) -> {out}')
        if 'inlier=' in out:
            inl = int(out.split('inlier=')[1].split('%')[0])
            if inl > best_inl:
                best_inl = inl
                best_line = out
                pstr = out.split('pose=(')[1].split(')')[0]
                parts = pstr.split(',')
                best_pose = (float(parts[0]), float(parts[1]), float(parts[2].split('=')[1].replace('deg', '').strip()))

    print(f'\n[verify_rmul_localization] BEST MATCH: {best_line}')

    # Render 3-color visual overlay PNG (gray prior + green inliers + red outliers)
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        from scipy.spatial import cKDTree

        prior = read_pcd(prior_pcd)
        prior_low = prior[(prior[:, 2] >= 0.08) & (prior[:, 2] <= 1.00)]
        tree = cKDTree(prior_low)

        x0, y0, yaw_deg = best_pose
        yr = math.radians(yaw_deg)
        c, s = math.cos(yr), math.sin(yr)
        z_field = scan[:, 2] + 0.05
        low_scan = scan[(z_field >= 0.08) & (z_field <= 1.00)]
        wx = c * low_scan[:, 0] - s * low_scan[:, 1] + x0
        wy = s * low_scan[:, 0] + c * low_scan[:, 1] + y0
        wz = low_scan[:, 2] + 0.05
        pts_w = np.column_stack([wx, wy, wz])
        roi = (wx >= -0.5) & (wx <= 8.5) & (wy >= -0.5) & (wy <= 12.5)
        pts_w = pts_w[roi]
        dists, _ = tree.query(pts_w)
        inl_mask = dists <= 0.12

        fig, ax = plt.subplots(figsize=(7.5, 10.5), dpi=130)
        ax.scatter(prior_low[::2, 0], prior_low[::2, 1], s=1.2, c='#9aa0a6', label='CAD Prior (z in 0.08-1.0m)')
        ax.scatter(pts_w[~inl_mask, 0], pts_w[~inl_mask, 1], s=4.0, c='#e53935', alpha=0.8, label=f'Outliers ({int((~inl_mask).sum())})')
        ax.scatter(pts_w[inl_mask, 0], pts_w[inl_mask, 1], s=4.5, c='#00c853', alpha=0.9, label=f'Inliers <=12cm ({int(inl_mask.sum())}, {100*inl_mask.mean():.1f}%)')
        ax.plot([x0], [y0], marker='*', markersize=14, color='#1e88e5', label=f'Matched Pose ({x0:.2f}, {y0:.2f}, {yaw_deg:.1f} deg)')
        ax.set_aspect('equal')
        ax.set_xlim(-0.8, 8.8)
        ax.set_ylim(-0.8, 12.8)
        ax.set_title(f'Phase 1 Real RMUL Bag vs STEP CAD Match (raw high/ceiling={ceiling_pct:.1f}% filtered)\n{best_line}')
        ax.set_xlabel('X (m, self_field)')
        ax.set_ylabel('Y (m, self_field)')
        ax.grid(True, alpha=0.25)
        ax.legend(loc='upper right', fontsize=8)
        fig.tight_layout()
        out_png = report_dir / 'rmul_real_bag_match_overlay.png'
        fig.savefig(out_png)
        plt.close(fig)
        print(f'[verify_rmul_localization] Saved visual overlay report: {out_png}')
    except Exception as e:
        print(f'[verify_rmul_localization] Plot skipped: {e}')

    (report_dir / 'summary.json').write_text(json.dumps({
        'total_raw_pts': total_pts,
        'ceiling_pct': round(ceiling_pct, 2),
        'best_inlier_pct': best_inl,
        'best_pose': {'x': best_pose[0], 'y': best_pose[1], 'yaw_deg': best_pose[2]},
        'best_line': best_line,
    }, indent=2))
    return 0 if best_inl >= 55 else 1


if __name__ == '__main__':
    sys.exit(main())
