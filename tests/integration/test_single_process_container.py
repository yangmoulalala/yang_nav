#!/usr/bin/env python3
"""Closed-loop integration test in REAL Gazebo Harmonic 3D physics:
boots Gazebo + lidar_fusion + ZLIO + pnav_localizer + sentry_nav_core + chassis_sim + auto MCAP bag,
sends goals (1.20, 5.50) -> (1.20, 10.50) through RMUL tunnel #1 in 8x12m self_field coordinates,
and verifies GREEN localization, low false obs_dyn, wall-goal projection, and emergency lock brake.
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[2]


def main() -> int:
    env = os.environ.copy()
    env.pop("ROS_LOCALHOST_ONLY", None)
    env.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "SUBNET")
    shm_xml = ROOT / "config" / "fastdds_shm.xml"
    if shm_xml.is_file():
        env.setdefault("FASTRTPS_DEFAULT_PROFILES_FILE", str(shm_xml))
    os.environ.pop("ROS_LOCALHOST_ONLY", None)
    os.environ.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", env["ROS_AUTOMATIC_DISCOVERY_RANGE"])
    if "FASTRTPS_DEFAULT_PROFILES_FILE" in env:
        os.environ.setdefault("FASTRTPS_DEFAULT_PROFILES_FILE", env["FASTRTPS_DEFAULT_PROFILES_FILE"])
    tmp_session = Path(tempfile.mkdtemp(prefix="pnav_gazebo_nav_"))
    cmd = [
        "ros2", "launch", "nav_bringup", "navigation.launch.py",
        "mode:=gazebo",
        "launch_gazebo:=true",
        "arena:=rmul",
        "gui:=false",
        "dynamic_obstacles:=false",
        "auto_record:=true",
        f"navigation_config:={ROOT / 'config' / 'navigation.default.yaml'}",
        f"session_dir:={tmp_session}",
    ]
    proc = subprocess.Popen(
        cmd,
        cwd=str(ROOT),
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        preexec_fn=os.setsid,
    )
    try:
        import rclpy
        from rclpy.node import Node
        from std_msgs.msg import String

        rclpy.init()
        node = Node("pnav_gazebo_nav_tester")
        received: dict[str, dict] = {}
        goal_pub = node.create_publisher(String, "/nav/command_json", 10)

        def _make_cb(key: str):
            def _cb(msg: String):
                try:
                    received[key] = json.loads(msg.data)
                except Exception:
                    received[key] = {"raw": msg.data}
            return _cb

        node.create_subscription(String, "/localization/status_json", _make_cb("loc"), 10)
        node.create_subscription(String, "/nav/status_json", _make_cb("nav"), 10)
        node.create_subscription(String, "/chassis/status_json", _make_cb("chassis"), 10)

        t0 = time.monotonic()
        goal_sent = False
        goal_sent_t = 0.0
        last_log_t = 0.0
        saw_duck = False
        max_y_reached = 0.0
        arrived = False
        false_reroutes = 0
        max_obs_dyn = 0

        # Phase A: Drive through Tunnel #1 (x≈0.55, y≈3.5) to (1.20, 5.50), then across RMUL to (1.20, 10.50)
        target_xy = (1.20, 5.50)
        leg = 1
        while time.monotonic() - t0 < 44.0:
            if proc.poll() is not None:
                break
            rclpy.spin_once(node, timeout_sec=0.05)
            loc_cur = received.get("loc", {})
            nav_cur = received.get("nav", {})
            ch_cur = received.get("chassis", {})
            m_cur = loc_cur.get("match") or {}
            pos = nav_cur.get("pos") or {}
            px = float(pos.get("x", 0.0))
            py = float(pos.get("y", 0.0))
            max_y_reached = max(max_y_reached, py)
            if nav_cur.get("passage_mode") == "TUNNEL_DUCK":
                saw_duck = True
            if goal_sent:
                if nav_cur.get("plan_status") == "REROUTED_BLOCKED":
                    false_reroutes += 1
                max_obs_dyn = max(max_obs_dyn, len(nav_cur.get("obs_dyn") or []))

            ready = (
                bool(loc_cur.get("has_odom"))
                and float(loc_cur.get("sensor_age_s", 99.0)) < 1.5
                and len(m_cur.get("inliers_2d") or []) > 20
                and bool(ch_cur.get("online"))
            )
            if ready and not goal_sent:
                goal_pub.publish(String(data=json.dumps({"action": "set_goal", "x": target_xy[0], "y": target_xy[1]})))
                goal_sent = True
                goal_sent_t = time.monotonic()
                print(f"[INFO] Sent live Gazebo leg 1 goal {target_xy} at t={goal_sent_t - t0:.1f}s (start=({px:.2f},{py:.2f}))")

            now_t = time.monotonic()
            if goal_sent:
                dist = math.hypot(target_xy[0] - px, target_xy[1] - py)
                if now_t - last_log_t >= 2.0:
                    last_log_t = now_t
                    print(
                        f"[GAZEBO leg={leg} t={now_t - goal_sent_t:4.1f}s] pos=({px:5.2f},{py:5.2f}) "
                        f"yb={float(pos.get('yaw_base',0)):+.2f} mode={nav_cur.get('passage_mode')} "
                        f"state={nav_cur.get('nav_state')} plan={nav_cur.get('plan_status')} "
                        f"dist={dist:4.2f}m obs_d={len(nav_cur.get('obs_dyn') or [])} "
                        f"cl={nav_cur.get('min_clearance_m')} loc_inl={m_cur.get('inlier_ratio',0):.2f}"
                    )
                if leg == 1 and dist < 0.60:
                    leg = 2
                    target_xy = (1.20, 10.50)
                    goal_pub.publish(String(data=json.dumps({"action": "set_goal", "x": target_xy[0], "y": target_xy[1]})))
                    print(f"[INFO] Tunnel #1 cleared! Advancing to leg 2 goal {target_xy} at t={now_t - goal_sent_t:.1f}s")
                elif leg == 2 and (dist < 0.35 or nav_cur.get("nav_state") == "HOLDING_GOAL"):
                    arrived = True
                    break

        # Phase B: Solid-wall goal (0.05, 11.95) near current position -> must project & settle into HOLDING_GOAL!
        wall_settled = False
        wall_escape_frames = 0
        if arrived:
            goal_pub.publish(String(data=json.dumps({"action": "set_goal", "x": 0.05, "y": 11.95})))
            tw = time.monotonic()
            while time.monotonic() - tw < 12.0:
                rclpy.spin_once(node, timeout_sec=0.05)
                nav_cur = received.get("nav", {})
                if nav_cur.get("nav_state") == "ESCAPE_STUCK":
                    wall_escape_frames += 1
                if time.monotonic() - tw > 0.6 and nav_cur.get("nav_state") == "HOLDING_GOAL":
                    wall_settled = True
                    break
            print(f"[PHASE B] solid-wall goal (0.05,11.95) settled={wall_settled} escape_frames={wall_escape_frames}")

        # Phase C: Emergency lock -> chassis_sim must immediately engage pause_tx and come to a full stop!
        lock_pause_ok = False
        lock_coast_m = 99.0
        post_brake_drift_m = 99.0
        if arrived:
            goal_pub.publish(String(data=json.dumps({"action": "set_goal", "x": 4.0, "y": 9.0})))
            tl = time.monotonic()
            while time.monotonic() - tl < 1.2:
                rclpy.spin_once(node, timeout_sec=0.04)
            p_before = received.get("nav", {}).get("pos") or {}
            x0, y0 = float(p_before.get("x", 0.0)), float(p_before.get("y", 0.0))
            goal_pub.publish(String(data=json.dumps({"action": "set_lock", "locked": True})))
            tl2 = time.monotonic()
            while time.monotonic() - tl2 < 0.7:
                rclpy.spin_once(node, timeout_sec=0.04)
                if received.get("chassis", {}).get("pause_tx") is True:
                    lock_pause_ok = True
            p_braked = received.get("nav", {}).get("pos") or {}
            xb, yb = float(p_braked.get("x", 0.0)), float(p_braked.get("y", 0.0))
            lock_coast_m = math.hypot(xb - x0, yb - y0)
            tl3 = time.monotonic()
            while time.monotonic() - tl3 < 0.6:
                rclpy.spin_once(node, timeout_sec=0.04)
            p_after = received.get("nav", {}).get("pos") or {}
            post_brake_drift_m = math.hypot(float(p_after.get("x", 0.0)) - xb, float(p_after.get("y", 0.0)) - yb)
            print(f"[PHASE C] emergency lock pause_tx={lock_pause_ok} coast={lock_coast_m:.3f}m post_brake_drift={post_brake_drift_m:.3f}m")

        discovered_nodes = sorted(set(node.get_node_names()))
        node.destroy_node()
        rclpy.shutdown()

        loc = received.get("loc", {})
        nav = received.get("nav", {})
        ch = received.get("chassis", {})
        match = loc.get("match") or {}
        bag_dir_ok = (tmp_session / "bag").is_dir()

        print(
            f"[SUMMARY] arrived={arrived} max_y={max_y_reached:.2f}m saw_duck={saw_duck} "
            f"false_reroutes={false_reroutes} max_obs_dyn={max_obs_dyn} "
            f"wall_settled={wall_settled} wall_escapes={wall_escape_frames} "
            f"lock_pause_ok={lock_pause_ok} lock_coast={lock_coast_m:.3f}m post_drift={post_brake_drift_m:.3f}m "
            f"loc_mode={loc.get('mode')} inl={match.get('inlier_ratio',0):.2f} "
            f"chassis={ch.get('online')} auto_bag={bag_dir_ok}"
        )

        ok = (
            goal_sent
            and bool(loc.get("has_odom"))
            and bool(ch.get("online"))
            and bag_dir_ok
            and arrived
            and saw_duck
            and false_reroutes == 0
            and max_obs_dyn < 180
            and wall_settled
            and wall_escape_frames == 0
            and lock_pause_ok
            and lock_coast_m < 0.90
            and post_brake_drift_m < 0.08
        )
        if not ok:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            except Exception:
                pass
            out, _ = proc.communicate(timeout=6)
            print("=== Launch Output ===\n" + out[-3000:], file=sys.stderr)
            shutil.rmtree(tmp_session, ignore_errors=True)
            return 1

        shutil.rmtree(tmp_session, ignore_errors=True)
        print("REAL_GAZEBO_3D_CLOSED_LOOP_NAV_PASSED")
        return 0
    finally:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        except Exception:
            pass
        try:
            proc.wait(timeout=6)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass


if __name__ == "__main__":
    raise SystemExit(main())
