"""Closed-loop dynamic obstacle patrol controller for Gazebo Harmonic.

Drives each moving opponent-robot model defined in :mod:`sentry_gazebo.arena_spec`
(or overridden via ``config/sim.yaml``) along its configured waypoints using
Gazebo's ``VelocityControl`` and ``PosePublisher`` plugins over ``gz-transport``.

Ground-truth obstacle poses are kept strictly inside ``/sim/*`` and are never
consumed by localization or navigation; the sentry perceives these obstacles
purely through real 3D ``gpu_lidar`` returns.

ROS 2 interface
---------------
- ``/sim/dynamic_obstacles_json`` (``std_msgs/String``, 5 Hz): diagnostic state
- ``/sim/dynamic_obstacles/command_json`` (``std_msgs/String``): runtime control
  ``{"action": "pause" | "resume" | "set_speed_scale", "scale": 1.0}``
"""
import json
import math
import threading

from sentry_gazebo import arena_spec as A


def _wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(v, lo, hi):
    if not math.isfinite(v):
        return lo if 0.0 < lo else (hi if 0.0 > hi else 0.0)
    return lo if v < lo else (hi if v > hi else v)


def _quat_to_rpy(q):
    """Unit quaternion ``(w, x, y, z)`` -> ``(roll, pitch, yaw)`` in radians."""
    w, x, y, z = q
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)
    sinp = _clamp(2.0 * (w * y - z * x), -1.0, 1.0)
    pitch = math.asin(sinp)
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)
    return roll, pitch, yaw


def _quat_rotate_inv(q, v):
    """Rotate world vector ``v`` into body frame using inverse of ``q = (w, x, y, z)``."""
    w, x, y, z = q[0], -q[1], -q[2], -q[3]
    vx, vy, vz = v
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


class PatrolTracker:
    """Pure closed-loop waypoint patrol & attitude-hold controller for one obstacle."""

    def __init__(self, spec, arrival_tol=0.08):
        self.name = spec['name']
        self.waypoints = tuple(spec['waypoints'])
        self.floor_z = float(spec['floor_z'])
        self.size = tuple(spec['size'])
        self.target_z = self.floor_z + self.size[2] * 0.5
        self.base_speed = max(0.0, float(spec['speed']))
        self.pause_s = max(0.0, float(spec['pause_s']))
        self.arrival_tol = max(0.02, float(arrival_tol))

        self.target_idx = 1 if len(self.waypoints) >= 2 else 0
        self.direction = 1
        self.pause_until_s = -1.0
        self.last_t_s = -1.0

    def _advance_waypoint(self):
        n_wp = len(self.waypoints)
        if n_wp <= 1:
            self.target_idx = 0
            return
        nxt = self.target_idx + self.direction
        if nxt >= n_wp:
            self.direction = -1
            nxt = n_wp - 2
        elif nxt < 0:
            self.direction = 1
            nxt = 1
        self.target_idx = nxt

    def compute_body_twist(self, pos_xyz, quat_wxyz, t_now, paused=False, speed_scale=1.0):
        """Return ``((vx, vy, vz), (wx, wy, wz))`` in the obstacle's body frame."""
        if not all(math.isfinite(v) for v in pos_xyz + quat_wxyz) or not math.isfinite(t_now):
            return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)

        if self.last_t_s >= 0.0 and t_now < self.last_t_s:
            self.pause_until_s = -1.0
        self.last_t_s = t_now

        cx, cy, cz = pos_xyz
        roll, pitch, yaw = _quat_to_rpy(quat_wxyz)

        # Hold exact floor height and upright orientation even after physical bumps.
        vz_w = _clamp(4.0 * (self.target_z - cz), -0.5, 0.5)
        wx_w = _clamp(-5.0 * roll, -1.5, 1.5)
        wy_w = _clamp(-5.0 * pitch, -1.5, 1.5)

        vx_w = 0.0
        vy_w = 0.0
        wz_w = 0.0

        scale_val = float(speed_scale) if math.isfinite(speed_scale) else 0.0
        eff_speed = max(0.0, self.base_speed * max(0.0, scale_val))
        if not paused:
            tx, ty = self.waypoints[self.target_idx]
            dx = tx - cx
            dy = ty - cy
            dist = math.hypot(dx, dy)

            if len(self.waypoints) == 1:
                if eff_speed > 1e-4 and dist > 0.03:
                    v_hold = min(eff_speed, dist * 2.0)
                    vx_w = v_hold * dx / dist
                    vy_w = v_hold * dy / dist
            else:
                if self.pause_until_s > 0.0 and t_now < self.pause_until_s:
                    # Dwelling at waypoint turnaround
                    pass
                elif dist <= self.arrival_tol:
                    self._advance_waypoint()
                    if self.pause_s > 0.0:
                        self.pause_until_s = t_now + self.pause_s
                elif eff_speed > 1e-4:
                    v_mag = min(eff_speed, max(0.15, dist * 2.5))
                    vx_w = v_mag * dx / dist
                    vy_w = v_mag * dy / dist
                    heading = math.atan2(dy, dx)
                    wz_w = _clamp(2.5 * _wrap_angle(heading - yaw), -2.2, 2.2)

        lin_b = _quat_rotate_inv(quat_wxyz, (vx_w, vy_w, vz_w))
        ang_b = _quat_rotate_inv(quat_wxyz, (wx_w, wy_w, wz_w))
        return lin_b, ang_b


def main(argv=None):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from std_msgs.msg import String

    try:
        from gz.msgs10.pose_pb2 import Pose
        from gz.msgs10.twist_pb2 import Twist as GzTwist
        from gz.transport13 import Node as GzNode
    except ImportError as exc:
        raise RuntimeError(
            'gz-transport python bindings not available (%s); install python3-gz-transport13' % exc
        ) from exc

    class DynamicObstaclesSim(Node):
        def __init__(self):
            super().__init__('dynamic_obstacles_sim')
            arena = self.declare_parameter('arena', 'rmul').value
            sim_config = self.declare_parameter('sim_config', '').value
            obstacles_json = self.declare_parameter('obstacles_json', '').value
            self.rate_hz = float(self.declare_parameter('rate_hz', 25.0).value)

            if obstacles_json:
                raw = json.loads(obstacles_json)
                default_floor = 0.01 if arena in ('rmul', 'custom_room') else A.RMUC_SPAWN_FLOOR_Z
                specs = A.normalize_dynamic_obstacles(raw, default_floor_z=default_floor)
            else:
                _enabled, specs = A.load_dynamic_obstacles(arena=arena, config_path=sim_config or None)

            self._lock = threading.Lock()
            self._paused = False
            self._speed_scale = 1.0
            self._trackers = [PatrolTracker(s) for s in specs]
            self._poses = {}
            self._pose_received = {}
            self._last_cmd = {}
            self._gz = GzNode()
            self._gz_pubs = {}

            for spec, tracker in zip(specs, self._trackers):
                name = spec['name']
                wps = spec['waypoints']
                x0, y0 = wps[0]
                yaw0 = math.atan2(wps[1][1] - y0, wps[1][0] - x0) if len(wps) >= 2 else 0.0
                self._poses[name] = (
                    (x0, y0, tracker.target_z),
                    (math.cos(0.5 * yaw0), 0.0, 0.0, math.sin(0.5 * yaw0)),
                )
                self._pose_received[name] = False
                self._gz_pubs[name] = self._gz.advertise(A.dyn_obs_cmd_topic(name), GzTwist)
                self._subscribe_pose(name)

            self._status_pub = self.create_publisher(String, '/sim/dynamic_obstacles_json', 10)
            self._cmd_sub = self.create_subscription(
                String, '/sim/dynamic_obstacles/command_json', self._on_command, 10)

            self._tick_count = 0
            self.create_timer(1.0 / max(5.0, self.rate_hz), self._on_tick)
            self.get_logger().info(
                'dynamic_obstacles_sim ready: arena=%s count=%d names=%s'
                % (arena, len(self._trackers), [t.name for t in self._trackers]))

        def _subscribe_pose(self, name):
            topic = A.dyn_obs_pose_topic(name)

            def _cb(msg):
                pos = (msg.position.x, msg.position.y, msg.position.z)
                quat = (msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z)
                if not all(math.isfinite(v) for v in pos + quat):
                    return
                with self._lock:
                    self._poses[name] = (pos, quat)
                    self._pose_received[name] = True

            if not self._gz.subscribe(Pose, topic, _cb):
                self.get_logger().warn('failed to subscribe to gz pose topic %s' % topic)

        def _on_command(self, msg):
            try:
                data = json.loads(msg.data)
            except Exception:
                return
            action = str(data.get('action', '')).strip().lower()
            with self._lock:
                if action == 'pause':
                    self._paused = True
                elif action == 'resume':
                    self._paused = False
                elif action == 'set_speed_scale':
                    sc = float(data.get('scale', 1.0))
                    if math.isfinite(sc) and sc >= 0.0:
                        self._speed_scale = min(3.0, sc)

        def _on_tick(self):
            t_now = self.get_clock().now().nanoseconds * 1e-9
            if t_now <= 0.0:
                return
            with self._lock:
                paused = self._paused
                speed_scale = self._speed_scale
                poses_snap = dict(self._poses)
                received_snap = dict(self._pose_received)

            status_items = []
            for tr in self._trackers:
                pos, quat = poses_snap[tr.name]
                if not received_snap.get(tr.name, False):
                    lin_b, ang_b = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
                else:
                    lin_b, ang_b = tr.compute_body_twist(pos, quat, t_now, paused=paused, speed_scale=speed_scale)
                tw = GzTwist()
                tw.linear.x, tw.linear.y, tw.linear.z = lin_b
                tw.angular.x, tw.angular.y, tw.angular.z = ang_b
                self._gz_pubs[tr.name].publish(tw)
                status_items.append({
                    'name': tr.name,
                    'x': round(pos[0], 3),
                    'y': round(pos[1], 3),
                    'z': round(pos[2], 3),
                    'target_idx': tr.target_idx,
                    'speed': round(tr.base_speed * speed_scale, 3),
                })

            self._tick_count += 1
            if self._tick_count % max(1, int(round(self.rate_hz / 5.0))) == 0:
                out = String()
                out.data = json.dumps({
                    'paused': paused,
                    'speed_scale': speed_scale,
                    'obstacles': status_items,
                })
                self._status_pub.publish(out)

        def stop_all(self):
            zero = GzTwist()
            for pub in self._gz_pubs.values():
                try:
                    pub.publish(zero)
                except Exception:
                    pass

    rclpy.init(args=argv)
    node = DynamicObstaclesSim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop_all()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
