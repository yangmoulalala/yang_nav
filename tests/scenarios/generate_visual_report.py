#!/usr/bin/env python3
"""Generate 4-piece visual verification report from sentry_sim_runner JSONL traces:
  1. overview_trajectory.png
  2. keyframe_snapshots.png
  3. metrics_curves.png
  4. replay.gif + report.html
"""
import json
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'src' / 'navigation' / 'nav_terrain'))
from nav_terrain.terrain_v2 import read_terrain_bin


def load_trace(path: Path):
    rows = []
    if not path.is_file():
        return rows
    for line in path.read_text().splitlines():
        if line.strip():
            rows.append(json.loads(line))
    return rows


def draw_square(ax, x, y, yaw, width=0.594, color='#ff6d00', lw=1.6, alpha=0.9):
    b = 0.5 * width
    corners = np.array([[-b, -b], [b, -b], [b, b], [-b, b], [-b, -b]])
    c, s = math.cos(yaw), math.sin(yaw)
    R = np.array([[c, -s], [s, c]])
    wc = corners @ R.T + np.array([x, y])
    ax.plot(wc[:, 0], wc[:, 1], color=color, lw=lw, alpha=alpha)


def draw_terrain_bg(ax, terrain_dict, scenario_name):
    if scenario_name == 'drift40cm_tunnel':
        ax.add_patch(patches.Rectangle((5.5, 0.1), 0.8, 3.5, color='#37474f', alpha=0.85))
        ax.add_patch(patches.Rectangle((5.5, 4.4), 0.8, 3.5, color='#37474f', alpha=0.85))
        ax.add_patch(patches.Rectangle((5.5, 3.6), 0.8, 0.8, color='#3f51b5', alpha=0.35, label='0.80x0.25m Tunnel'))
        ax.set_xlim(0, 12); ax.set_ylim(0, 8)
    elif scenario_name == 'slope_climb_align':
        ax.add_patch(patches.Rectangle((4.0, 2.0), 3.0, 4.0, color='#ff9800', alpha=0.30, label='Slope Region'))
        ax.set_xlim(0, 12); ax.set_ylim(0, 8)
    elif scenario_name == 'start_buried_escape':
        ax.add_patch(patches.Rectangle((0.8, 3.0), 1.8, 2.0, color='#e53935', alpha=0.35, label='Obstacle (Start Buried)'))
        ax.set_xlim(0, 10); ax.set_ylim(0, 8)
    elif terrain_dict is not None:
        ox, oy = terrain_dict['origin']
        res = terrain_dict['resolution']
        w, h = terrain_dict['width'], terrain_dict['height']
        lab = terrain_dict['label']
        img = np.ones((h, w, 3), dtype=np.float32) * 0.96
        img[lab == 1] = [0.22, 0.28, 0.32]   # Wall
        img[lab == 7] = [0.25, 0.32, 0.71]   # Tunnel
        img[lab == 2] = [1.0, 0.60, 0.0]     # Slope
        x_hi = ox + w * res
        y_hi = oy + h * res
        ax.imshow(img, origin='lower', extent=[ox, x_hi, oy, y_hi], alpha=0.85)
        ax.set_xlim(ox - 0.3, x_hi + 0.3); ax.set_ylim(oy - 0.3, y_hi + 0.3)
        if scenario_name == 'enemy_block_reroute':
            cx, cy = ox + 0.5 * (w * res), oy + 0.5 * (h * res)
            if (w * res) < (h * res):  # 8x12m vertical self_field orientation
                for ex in (cx - 1.0, cx, cx + 1.0):
                    ax.add_patch(patches.Circle((ex, cy), 0.55, color='#d32f2f', alpha=0.75))
            else:  # 12x8m horizontal orientation
                for ey in (cy - 1.0, cy, cy + 1.0):
                    ax.add_patch(patches.Circle((cx, ey), 0.55, color='#d32f2f', alpha=0.75))


def main():
    out_dir = Path(sys.argv[1]) if len(sys.argv) > 1 else (REPO / 'tests' / 'reports' / 'phase2_sim')
    terrain_path = Path(sys.argv[2]) if len(sys.argv) > 2 else (REPO / 'maps' / 'cad_rmul' / 'terrain.bin')
    if not terrain_path.is_file():
        fallback = REPO / 'maps' / 'rmul' / 'RMUL2027_3V3_V1.0.0_terrain' / 'terrain.bin'
        if fallback.is_file():
            terrain_path = fallback
    terrain_dict = read_terrain_bin(terrain_path) if terrain_path.is_file() else None

    scenarios = [
        'rmul_cross_field', 'start_buried_escape', 'bump_reacquire',
        'enemy_block_reroute', 'drift40cm_tunnel', 'slope_climb_align',
    ]
    traces = {s: load_trace(out_dir / f'{s}.jsonl') for s in scenarios}

    # 1. overview_trajectory.png (2x3)
    fig, axes = plt.subplots(2, 3, figsize=(15, 8.5), dpi=130)
    for ax, name in zip(axes.flat, scenarios):
        draw_terrain_bg(ax, terrain_dict, name)
        tr = traces[name]
        if tr:
            xs = [r['x'] for r in tr]
            ys = [r['y'] for r in tr]
            spd = [math.hypot(r['vx'], r['vy']) for r in tr]
            sc = ax.scatter(xs, ys, c=spd, cmap='viridis', s=6, vmin=0, vmax=2.2, zorder=4)
            ax.plot([xs[0]], [ys[0]], 'go', markersize=7, label='Start', zorder=5)
            ax.plot([tr[0]['gx']], [tr[0]['gy']], 'r*', markersize=11, label='Goal', zorder=5)
            final_d = tr[-1]['d_goal']
            max_ms = max(r['ms'] for r in tr)
            ax.set_title(f'{name}\nfinal_d={final_d:.2f}m | max_mppi={max_ms:.2f}ms', fontsize=9)
        ax.set_aspect('equal')
        ax.grid(True, alpha=0.2)
    fig.suptitle('Phase 2 Closed-Loop Overview (50Hz Standalone Omni-MPPI + Always-Plan A*)', fontsize=12)
    fig.tight_layout()
    fig.savefig(out_dir / 'overview_trajectory.png')
    plt.close(fig)

    # 2. keyframe_snapshots.png (2x2 zoom on critical scenarios with rotated square footprint!)
    fig, axes = plt.subplots(2, 2, figsize=(12, 9), dpi=130)
    focus = ['drift40cm_tunnel', 'enemy_block_reroute', 'start_buried_escape', 'bump_reacquire']
    for ax, name in zip(axes.flat, focus):
        draw_terrain_bg(ax, terrain_dict, name)
        tr = traces[name]
        if tr:
            xs = [r['x'] for r in tr]
            ys = [r['y'] for r in tr]
            ax.plot(xs, ys, color='#00c853', lw=2.0, label='True Path')
            if name == 'drift40cm_tunnel':
                ex = [r['est_x'] for r in tr]; ey = [r['est_y'] for r in tr]
                ax.plot(ex, ey, '--', color='#90a4ae', lw=1.2, label='Drifted Est Pose (+40cm)')
            step = max(1, len(tr) // 12)
            for r in tr[::step]:
                col = '#3f51b5' if r['yaw_mode'] == 2 else ('#ff9800' if r['yaw_mode'] == 1 else '#ff6d00')
                draw_square(ax, r['x'], r['y'], r['yaw_b'], color=col, lw=1.2, alpha=0.8)
            ax.plot([tr[0]['gx']], [tr[0]['gy']], 'r*', markersize=12)
        ax.set_title(name, fontsize=10)
        ax.set_aspect('equal'); ax.grid(True, alpha=0.25); ax.legend(fontsize=8)
    fig.suptitle('Critical Keyframe Snapshots (Blue Square = Ducked 0.594m Aligned)', fontsize=12)
    fig.tight_layout()
    fig.savefig(out_dir / 'keyframe_snapshots.png')
    plt.close(fig)

    # 3. metrics_curves.png (4-panel curves across key scenarios)
    fig, axes = plt.subplots(2, 2, figsize=(12, 7.5), dpi=130)
    for name in ['rmul_cross_field', 'drift40cm_tunnel', 'bump_reacquire', 'enemy_block_reroute']:
        tr = traces[name]
        if not tr: continue
        ts = [r['t'] for r in tr]
        axes[0, 0].plot(ts, [math.hypot(r['vx'], r['vy']) for r in tr], label=name)
        axes[0, 1].plot(ts, [r['d_goal'] for r in tr], label=name)
        axes[1, 0].plot(ts, [r['ms'] for r in tr], label=name)
        axes[1, 1].plot(ts, [r['yaw_mode'] for r in tr], label=name)
    axes[0, 0].set_title('True Speed (m/s)'); axes[0, 0].legend(fontsize=7); axes[0, 0].grid(True, alpha=0.25)
    axes[0, 1].set_title('Distance to Goal (m) — Notice Bump Reacquire'); axes[0, 1].axhline(0.15, ls='--', c='g'); axes[0, 1].grid(True, alpha=0.25)
    axes[1, 0].set_title('Omni-MPPI Solve Time (ms)'); axes[1, 0].axhline(3.0, ls='--', c='r'); axes[1, 0].grid(True, alpha=0.25)
    axes[1, 1].set_title('Explicit yaw_mode (0=SPIN, 1=SLOPE, 2=TUNNEL_DUCK)'); axes[1, 1].grid(True, alpha=0.25)
    fig.tight_layout()
    fig.savefig(out_dir / 'metrics_curves.png')
    plt.close(fig)

    # 4. replay.gif (animated 40cm-drift tunnel passage) + report.html
    try:
        from PIL import Image
        tr = traces['drift40cm_tunnel']
        if tr:
            imgs = []
            step = max(1, len(tr) // 36)
            for idx in range(0, len(tr), step):
                fig, ax = plt.subplots(figsize=(6, 4), dpi=90)
                draw_terrain_bg(ax, terrain_dict, 'drift40cm_tunnel')
                xs = [r['x'] for r in tr[:idx + 1]]
                ys = [r['y'] for r in tr[:idx + 1]]
                ax.plot(xs, ys, color='#00c853', lw=2.0)
                r = tr[idx]
                col = '#3f51b5' if r['yaw_mode'] == 2 else '#ff6d00'
                draw_square(ax, r['x'], r['y'], r['yaw_b'], color=col, lw=2.2)
                ax.plot([r['gx']], [r['gy']], 'r*', markersize=11)
                ax.set_title(f'40cm Drift + 8 deg Tunnel Passage | t={r["t"]:.1f}s | {r["mode"]}', fontsize=9)
                ax.set_aspect('equal')
                fig.tight_layout()
                fig.canvas.draw()
                buf = np.asarray(fig.canvas.buffer_rgba())
                imgs.append(Image.fromarray(buf[:, :, :3]))
                plt.close(fig)
            if imgs:
                imgs[0].save(out_dir / 'replay.gif', save_all=True, append_images=imgs[1:], duration=110, loop=0)
    except Exception as e:
        print(f'[report] replay.gif skipped: {e}')

    rows_html = []
    for s in scenarios:
        tr = traces[s]
        if not tr: continue
        rows_html.append(
            f'<tr><td>{s}</td><td>{tr[-1]["d_goal"]:.3f} m</td>'
            f'<td>{max(r["ms"] for r in tr):.2f} ms</td>'
            f'<td>{"YES" if any(r["yaw_mode"]==2 for r in tr) else "-"}</td>'
            f'<td>{"YES" if any(r["yaw_mode"]==1 for r in tr) else "-"}</td></tr>'
        )
    html = f"""<!doctype html><html><head><meta charset="utf-8"><title>yang_nav v2 Phase 2 Visual Report</title>
<style>body{{font-family:system-ui,sans-serif;background:#0f172a;color:#e2e8f0;padding:24px;max-width:1280px;margin:auto}}
img{{max-width:100%;border-radius:8px;border:1px solid #334155;margin:12px 0}}
table{{border-collapse:collapse;width:100%;margin:16px 0}}th,td{{border:1px solid #334155;padding:8px 12px;text-align:left}}
th{{background:#1e293b}}</style></head><body>
<h1>yang_nav v2 Closed-Loop Verification Report</h1>
<table><tr><th>Scenario</th><th>Final Goal Dist</th><th>Max MPPI Solve</th><th>Tunnel Duck</th><th>Slope Lock</th></tr>
{''.join(rows_html)}</table>
<h2>1. Overview Trajectories</h2><img src="overview_trajectory.png">
<h2>2. Keyframe Snapshots</h2><img src="keyframe_snapshots.png">
<h2>3. Metrics Curves</h2><img src="metrics_curves.png">
<h2>4. 40cm-Drift Tunnel Replay</h2><img src="replay.gif">
</body></html>"""
    summary = {}
    for s in scenarios:
        tr = traces[s]
        if not tr:
            continue
        summary[s] = {
            'frames': len(tr),
            'final_goal_dist_m': round(float(tr[-1]['d_goal']), 4),
            'max_mppi_ms': round(float(max(r['ms'] for r in tr)), 3),
            'used_tunnel_duck': any(r['yaw_mode'] == 2 for r in tr),
            'used_slope_lock': any(r['yaw_mode'] == 1 for r in tr),
        }
    (out_dir / 'summary.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
    (out_dir / 'report.html').write_text(html, encoding='utf-8')
    print(f'[report] Generated 4-piece visual report + summary.json in {out_dir}')


if __name__ == '__main__':
    main()
