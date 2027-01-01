#!/usr/bin/env python3
"""Unified live single-process ROS 2 container end-to-end integration test.

Launches the exact production stack (`ros2 launch nav_bringup navigation.launch.py`)
against whatever live MID-360 UDP + STM32 USB-CDC hardware is configured in
`config/hardware.yaml` (real robot or externally started SimMaster).

Verifies every link in the unified pipeline:
  1. MID-360 UDP (`host_ip` <-> `lidar_ip`) -> `livox_ros_driver2` (`/livox/lidar`, `/livox/imu`, wall-clock synced)
  2. `livox_ros_driver2` -> `lidar_fusion` (`/lidar/points`)
  3. `lidar_fusion` + `/livox/imu` + TF (`hardware.yaml` extrinsics & IMU offset) -> `zlio` (`/odometry`)
  4. `zlio` -> `pnav_localizer` (`/localization/odometry`, gravity tilt < 3 deg)
  5. STM32 USB-CDC -> `chassis_comm` (`online=true`, `bad_crc=0`, `rx_frames` incrementing)
  6. `sentry_nav_core` (`/nav/status_json` active, emergency lock `set_lock=true` pauses `0xA3` TX)

When no MID-360 responds at `config/hardware.yaml`'s `lidar_ip:56000`, skips cleanly
unless `--require-live` is passed.
"""
from __future__ import annotations

import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import shutil
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import yaml

ROOT = Path(__file__).resolve().parents[2]


def _quat_tilt_deg(qx: float, qy: float, qz: float, qw: float) -> float:
    cz = max(-1.0, min(1.0, 1.0 - 2.0 * (qx * qx + qy * qy)))
    return math.degrees(math.acos(cz))


def _read_mid360_ips(hw_path: Path) -> tuple[str, str]:
    host_ip, lidar_ip = '192.168.10.50', '192.168.10.145'
    if hw_path.is_file():
        hw = yaml.safe_load(hw_path.read_text(encoding='utf-8')) or {}
        for dev in (hw.get('lidar') or {}).get('devices') or []:
            if isinstance(dev, dict) and str(dev.get('name', '')).strip().lower() == 'mid360':
                host_ip = str(dev.get('host_ip', host_ip)).strip() or host_ip
                lidar_ip = str(dev.get('lidar_ip', lidar_ip)).strip() or lidar_ip
                break
    return host_ip, lidar_ip


def _probe_mid360(host_ip: str, lidar_ip: str, port: int = 56000, timeout: float = 0.4) -> bool:
    crc = 0xFFFF
    hdr = struct.pack('<BBHIHBB6s', 0xAA, 0, 24, 1, 0x0000, 0, 0, bytes(6))
    for b in hdr:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ (0x1021 if (crc & 0x8000) else 0)) & 0xFFFF
    pkt = hdr + struct.pack('<HI', crc, 0)
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.settimeout(timeout)
            s.bind((host_ip, 0))
            s.sendto(pkt, (lidar_ip, port))
            data, _ = s.recvfrom(256)
            return len(data) >= 24 and data[0] == 0xAA
    except OSError:
        return False


def main() -> int:
    parser = argparse.ArgumentParser(description='Unified live stack E2E verification')
    parser.add_argument('--require-live', action='store_true', help='Fail instead of skipping if no MID-360 responds')
    parser.add_argument('--hardware-config', default=str(ROOT / 'config' / 'hardware.yaml'))
    args = parser.parse_args()

    hw_path = Path(args.hardware_config)
    if not hw_path.is_file():
        hw_path = ROOT / 'config' / 'hardware.default.yaml'
    host_ip, lidar_ip = _read_mid360_ips(hw_path)
    if not _probe_mid360(host_ip, lidar_ip):
        msg = f'[SKIP] No live MID-360 detected at {lidar_ip}:56000 from {host_ip} (start SimMaster or power on robot to run live E2E)'
        if args.require_live:
            print(msg.replace('[SKIP]', '[FAIL]'), file=sys.stderr)
            return 1
        print(msg)
        return 0

    env = os.environ.copy()
    env.pop('ROS_LOCALHOST_ONLY', None)
    env.setdefault('ROS_AUTOMATIC_DISCOVERY_RANGE', 'SUBNET')
    env['ROS_DOMAIN_ID'] = env.get('ROS_DOMAIN_ID', '158')
    shm_xml = ROOT / 'config' / 'fastdds_shm.xml'
    if shm_xml.is_file():
        env.setdefault('FASTRTPS_DEFAULT_PROFILES_FILE', str(shm_xml))
    os.environ.update({
        'ROS_AUTOMATIC_DISCOVERY_RANGE': env['ROS_AUTOMATIC_DISCOVERY_RANGE'],
        'ROS_DOMAIN_ID': env['ROS_DOMAIN_ID'],
    })
    if 'FASTRTPS_DEFAULT_PROFILES_FILE' in env:
        os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'] = env['FASTRTPS_DEFAULT_PROFILES_FILE']

    tmp_dir = Path(tempfile.mkdtemp(prefix='pnav_live_e2e_'))
    nav_cfg_path = tmp_dir / 'navigation_live_e2e.yaml'
    base_nav = yaml.safe_load((ROOT / 'config' / 'navigation.default.yaml').read_text(encoding='utf-8')) or {}
    base_nav.setdefault('switches', {}).update({
        'use_prior_terrain_map': False,
        'match_on_startup': False,
        'continuous_match_correction': False,
    })
    base_nav.setdefault('arena', {})['spawn_pose_self'] = [0.0, 0.0, 0.0]
    nav_cfg_path.write_text(yaml.safe_dump(base_nav, sort_keys=False), encoding='utf-8')

    cmd = [
        'ros2', 'launch', 'nav_bringup', 'navigation.launch.py',
        'auto_record:=true',
        'default_control_locked:=false',
        f'hardware_config:={hw_path}',
        f'navigation_config:={nav_cfg_path}',
        f'session_dir:={tmp_dir / "session"}',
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
    launch_tail: deque[str] = deque(maxlen=300)

    def _drain():
        assert proc.stdout is not None
        for line in proc.stdout:
            launch_tail.append(line)

    threading.Thread(target=_drain, daemon=True).start()

    try:
        import rclpy
        from nav_msgs.msg import Odometry
        from rclpy.node import Node
        from sensor_msgs.msg import Imu, PointCloud2
        from std_msgs.msg import Float32, String

        rclpy.init()
        node = Node('pnav_live_e2e_tester')
        pub_nav_cmd = node.create_publisher(String, '/nav/command_json', 10)

        metrics = {
            'livox_pc_cnt': 0,
            'livox_pc_pts': 0,
            'livox_pc_age_s': 999.0,
            'livox_imu_cnt': 0,
            'livox_imu_age_s': 999.0,
            'fused_pc_cnt': 0,
            'fused_pc_pts': 0,
            'zlio_odom_cnt': 0,
            'loc_odom_cnt': 0,
            'loc_tilt_deg': 999.0,
            'big_yaw_cnt': 0,
        }
        latest: dict[str, dict] = {}

        def on_livox_pc(m: PointCloud2):
            metrics['livox_pc_cnt'] += 1
            metrics['livox_pc_pts'] = int(m.width * m.height)
            metrics['livox_pc_age_s'] = abs(time.time() - (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9))

        def on_livox_imu(m: Imu):
            metrics['livox_imu_cnt'] += 1
            metrics['livox_imu_age_s'] = abs(time.time() - (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9))

        def on_fused_pc(m: PointCloud2):
            metrics['fused_pc_cnt'] += 1
            metrics['fused_pc_pts'] = int(m.width * m.height)

        def on_zlio_odom(_m: Odometry):
            metrics['zlio_odom_cnt'] += 1

        def on_loc_odom(m: Odometry):
            metrics['loc_odom_cnt'] += 1
            q = m.pose.pose.orientation
            metrics['loc_tilt_deg'] = _quat_tilt_deg(q.x, q.y, q.z, q.w)

        def on_big_yaw(_m: Float32):
            metrics['big_yaw_cnt'] += 1

        def _json_cb(key: str):
            def _cb(msg: String):
                try:
                    latest[key] = json.loads(msg.data)
                except Exception:
                    pass
            return _cb

        node.create_subscription(PointCloud2, '/livox/lidar', on_livox_pc, 10)
        node.create_subscription(Imu, '/livox/imu', on_livox_imu, 50)
        node.create_subscription(PointCloud2, '/lidar/points', on_fused_pc, 10)
        node.create_subscription(Odometry, '/odometry', on_zlio_odom, 20)
        node.create_subscription(Odometry, '/localization/odometry', on_loc_odom, 20)
        node.create_subscription(Float32, '/chassis/big_yaw', on_big_yaw, 50)
        node.create_subscription(String, '/localization/status_json', _json_cb('loc'), 10)
        node.create_subscription(String, '/nav/status_json', _json_cb('nav'), 10)
        node.create_subscription(String, '/chassis/status_json', _json_cb('chassis'), 10)

        t0 = time.monotonic()
        link_ready = False
        while time.monotonic() - t0 < 20.0:
            if proc.poll() is not None:
                break
            rclpy.spin_once(node, timeout_sec=0.05)
            loc_st = latest.get('loc', {})
            nav_st = latest.get('nav', {})
            ch_st = latest.get('chassis', {})
            if (
                metrics['livox_pc_cnt'] >= 10
                and metrics['livox_imu_cnt'] >= 200
                and metrics['fused_pc_cnt'] >= 10
                and metrics['zlio_odom_cnt'] >= 10
                and metrics['loc_odom_cnt'] >= 10
                and bool(loc_st.get('has_odom'))
                and bool(nav_st.get('nav_state'))
                and bool(ch_st.get('online'))
                and int(ch_st.get('rx_frames', 0)) >= 50
            ):
                link_ready = True
                break

        lock_pause_ok = False
        if link_ready:
            pub_nav_cmd.publish(String(data=json.dumps({'action': 'set_lock', 'locked': True})))
            tl = time.monotonic()
            while time.monotonic() - tl < 1.5:
                rclpy.spin_once(node, timeout_sec=0.05)
                if latest.get('chassis', {}).get('pause_tx') is True:
                    lock_pause_ok = True
                    break
            pub_nav_cmd.publish(String(data=json.dumps({'action': 'set_lock', 'locked': False})))
            rclpy.spin_once(node, timeout_sec=0.1)

        ch_final = latest.get('chassis', {})
        loc_final = latest.get('loc', {})
        nav_final = latest.get('nav', {})
        bag_dir_ok = (tmp_dir / 'session' / 'bag').is_dir()
        node.destroy_node()
        rclpy.shutdown()

        print(
            f'[SUMMARY] host={host_ip} lidar={lidar_ip} '
            f'livox_pc={metrics["livox_pc_cnt"]}({metrics["livox_pc_pts"]}pts age={metrics["livox_pc_age_s"]:.2f}s) '
            f'imu={metrics["livox_imu_cnt"]}(age={metrics["livox_imu_age_s"]:.2f}s) '
            f'fused={metrics["fused_pc_cnt"]} zlio={metrics["zlio_odom_cnt"]} '
            f'loc_odom={metrics["loc_odom_cnt"]}(tilt={metrics["loc_tilt_deg"]:.2f}deg) '
            f'nav_state={nav_final.get("nav_state")} '
            f'ch_online={ch_final.get("online")} proto={ch_final.get("protocol")} port={ch_final.get("port")} '
            f'tx={ch_final.get("tx_frames",0)} rx={ch_final.get("rx_frames",0)} bad_crc={ch_final.get("bad_crc",0)} '
            f'lock_ok={lock_pause_ok} auto_bag={bag_dir_ok}',
            flush=True,
        )

        ok = (
            link_ready
            and metrics['livox_pc_pts'] >= 1000
            and metrics['livox_pc_age_s'] < 2.0
            and metrics['livox_imu_age_s'] < 1.0
            and metrics['loc_tilt_deg'] < 3.0
            and bool(loc_final.get('has_odom'))
            and bool(ch_final.get('online'))
            and int(ch_final.get('tx_frames', 0)) >= 20
            and int(ch_final.get('rx_frames', 0)) >= 50
            and int(ch_final.get('bad_crc', 0)) == 0
            and metrics['big_yaw_cnt'] >= 50
            and lock_pause_ok
            and bag_dir_ok
        )
        if not ok:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            except Exception:
                pass
            try:
                proc.wait(timeout=6)
            except Exception:
                pass
            print('=== Launch Output (tail) ===\n' + ''.join(launch_tail)[-4000:], file=sys.stderr)
            return 1

        print('UNIFIED_LIVE_STACK_E2E_PASSED', flush=True)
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
            try:
                proc.wait(timeout=3)
            except Exception:
                pass
        shutil.rmtree(tmp_dir, ignore_errors=True)


if __name__ == '__main__':
    raise SystemExit(main())
