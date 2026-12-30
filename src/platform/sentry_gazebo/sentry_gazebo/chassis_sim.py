"""Ordinary MCU interface: turret-frame XY, watchdog and measured feedback.

Only the simulator reads the physical joint. Localization receives the same
rigid gimbal_nav subtree as hardware; feedback does not create a chassis TF.
"""
from dataclasses import dataclass
import math
import time


FOLD_UNFOLDED = 0
FOLD_FOLDING = 1
FOLD_FOLDED = 2
FOLD_UNFOLDING = 3
FOLD_FAULT = 4

FOLD_STATE_NAMES = {
    FOLD_UNFOLDED: 'UNFOLDED',
    FOLD_FOLDING: 'FOLDING',
    FOLD_FOLDED: 'FOLDED',
    FOLD_UNFOLDING: 'UNFOLDING',
    FOLD_FAULT: 'FAULT',
}


@dataclass
class _TwistCmd:
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0


class _CommandState:
    """Self-contained command watchdog helper (decoupled from C++20 chassis_comm)."""

    def __init__(self, vel_timeout: float = 0.3, action_timeout: float = 0.3, action_only_yaw: bool = True):
        self.vel_timeout = vel_timeout
        self.action_timeout = action_timeout
        self.action_only_yaw = action_only_yaw
        self._vx = 0.0
        self._vy = 0.0
        self._stamp: float | None = None

    def invalidate_velocity(self) -> None:
        self._vx = 0.0
        self._vy = 0.0
        self._stamp = None

    def update_velocity(self, vx: float, vy: float, stamp: float) -> None:
        if not (math.isfinite(vx) and math.isfinite(vy) and math.isfinite(stamp)):
            self.invalidate_velocity()
            raise ValueError('velocity command must be finite')
        self._vx = float(vx)
        self._vy = float(vy)
        self._stamp = float(stamp)

    def command(self, stamp: float) -> _TwistCmd:
        if self._stamp is None or not (0.0 <= stamp - self._stamp <= self.vel_timeout):
            return _TwistCmd()
        return _TwistCmd(vx=self._vx, vy=self._vy, wz=0.0)


class DriveState:
    def __init__(self, yaw_offset=0.0, command_timeout=0.3, feedback_timeout=0.1):
        if not math.isfinite(yaw_offset):
            raise ValueError('gimbal_yaw_offset must be finite')
        if not all(math.isfinite(v) and v > 0 for v in (command_timeout, feedback_timeout)):
            raise ValueError('timeouts must be finite and positive')
        self.commands = _CommandState(command_timeout, command_timeout, action_only_yaw=True)
        self.yaw_offset = yaw_offset
        self.feedback_timeout = feedback_timeout
        self.angle = 0.0
        self.feedback_stamp = None

    def feedback(self, joint_angle, stamp):
        if not math.isfinite(joint_angle):
            self.feedback_stamp = None
            return
        # CAD yaw_joint rotates about chassis -Z. Simulator feedback is CCW +Z.
        self.angle = (-joint_angle + math.pi) % (2 * math.pi) - math.pi
        self.feedback_stamp = stamp

    def online(self, stamp):
        return (self.feedback_stamp is not None
                and 0 <= stamp - self.feedback_stamp <= self.feedback_timeout)

    def velocity(self, vx, vy, angular, stamp):
        if not math.isfinite(angular):
            self.commands.invalidate_velocity()
            raise ValueError('angular.z must be finite')
        self.commands.update_velocity(vx, vy, stamp)

    def measured_angle(self):
        return (self.angle + self.yaw_offset + math.pi) % (2 * math.pi) - math.pi

    def output(self, stamp):
        if not self.online(stamp):
            return 0.0, 0.0
        command = self.commands.command(stamp)
        angle = self.angle + self.yaw_offset
        c, s = math.cos(angle), math.sin(angle)
        return c * command.vx - s * command.vy, s * command.vx + c * command.vy


def main(args=None):
    import json
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.clock import Clock, ClockType
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Bool, Float32, Float64, String, UInt8

    class ChassisSim(Node):
        def __init__(self):
            super().__init__('chassis_sim')
            self.state = DriveState(
                self.declare_parameter('gimbal_yaw_offset', 0.0).value,
                self.declare_parameter('command_timeout', 0.3).value,
                self.declare_parameter('big_yaw_timeout', 0.1).value)
            self.yaw_mode = 0
            self.pause_tx = False
            self.free_spin_radps = float(self.declare_parameter('free_spin_radps', 0.0).value)
            self.fold_duration_s = max(0.0, float(self.declare_parameter('fold_duration_s', 0.35).value))
            self.fold_progress = 0.0
            self.fold_state = FOLD_UNFOLDED
            self.last_fold_t = None
            self.last_wz = 0.0
            self.last_wz_stamp = None
            self.tx_frames = 0
            self.rx_frames = 0
            self.drive = self.create_publisher(Twist, '/sim/chassis_cmd_vel', 1)
            self.target = self.create_publisher(Float64, '/sim/yaw_joint_target', 1)
            self.angle = self.create_publisher(Float32, '/chassis/big_yaw', 20)
            self.fold_pub = self.create_publisher(UInt8, '/chassis/fold_state', 20)
            self.status = self.create_publisher(Bool, '/chassis/big_yaw_online', QoSProfile(
                depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.status_json = self.create_publisher(String, '/chassis/status_json', 10)
            self.was_online = False
            self.status.publish(Bool(data=False))
            self.create_subscription(Twist, '/cmd_vel', self.velocity, 1)
            self.create_subscription(UInt8, '/chassis/yaw_mode', self.on_yaw_mode, 10)
            self.create_subscription(Bool, '/chassis/pause_tx', self.on_pause_tx, 10)
            self.create_subscription(Bool, '/sim/inject_fold_fault', self.on_inject_fold_fault, 10)
            self.create_subscription(JointState, '/sim/joint_states', self.feedback, 10)
            self.create_subscription(Float64, '/sim/turret_yaw', self.turn_turret, 1)
            steady = Clock(clock_type=ClockType.STEADY_TIME)
            self.create_timer(0.01, self.tick, clock=steady)
            self.create_timer(0.005, self.publish_feedback, clock=steady)
            self.create_timer(0.1, self.publish_status_json, clock=steady)
            self.get_logger().info('Gazebo MCU simulation: gimbal_nav XY at 100 Hz; yaw_mode=1/2 obeys angular.z; '
                                   'big-yaw feedback at 200 Hz.')

        def _now_s(self) -> float:
            """Use ROS sim clock once active (immune to RTF lag / Gazebo pause); fall back to monotonic."""
            ns = self.get_clock().now().nanoseconds
            if ns > 0:
                return ns * 1e-9
            return time.monotonic()

        def on_yaw_mode(self, msg):
            self.yaw_mode = int(msg.data)

        def on_inject_fold_fault(self, msg):
            if bool(msg.data):
                self.fold_state = FOLD_FAULT
                self.state.commands.invalidate_velocity()
                self.last_wz = 0.0
                self.last_wz_stamp = None
                self.drive.publish(Twist())
                self.get_logger().warn('Injected simulated FOLD_FAULT via /sim/inject_fold_fault')
            elif self.fold_state == FOLD_FAULT:
                self.fold_state = FOLD_FOLDED if self.fold_progress >= 1.0 else FOLD_UNFOLDED
                self.get_logger().info('Cleared simulated FOLD_FAULT via /sim/inject_fold_fault')

        def on_pause_tx(self, msg):
            self.pause_tx = bool(msg.data)
            if self.pause_tx:
                # Immediately brake Gazebo chassis on emergency lock (no 0.3s watchdog coasting!)
                self.state.commands.invalidate_velocity()
                self.last_wz = 0.0
                self.last_wz_stamp = None
                self.drive.publish(Twist())

        def velocity(self, msg):
            if self.pause_tx:
                return
            now = self._now_s()
            try:
                self.state.velocity(msg.linear.x, msg.linear.y, msg.angular.z, now)
                self.last_wz = float(msg.angular.z) if math.isfinite(msg.angular.z) else 0.0
                self.last_wz_stamp = now
                self.tx_frames += 1
            except ValueError as exc:
                self.last_wz = 0.0
                self.last_wz_stamp = None
                self.get_logger().error(str(exc), throttle_duration_sec=2.0)

        def feedback(self, msg):
            if 'yaw_joint' in msg.name:
                index = msg.name.index('yaw_joint')
                if index < len(msg.position):
                    self.state.feedback(msg.position[index], self._now_s())
                    self.rx_frames += 1

        def turn_turret(self, msg):
            if math.isfinite(msg.data):
                self.target.publish(Float64(data=-msg.data))

        def publish_feedback(self):
            now = self._now_s()
            if self.last_fold_t is None or now < self.last_fold_t:
                dt = 0.0
            else:
                dt = min(0.05, now - self.last_fold_t)
            self.last_fold_t = now
            # Freeze mechanical fold actuator during emergency pause_tx or FOLD_FAULT so locking inside a 250mm tunnel
            # can never unfold the robot into the ceiling.
            if self.fold_state != FOLD_FAULT and not self.pause_tx:
                if self.fold_duration_s <= 1e-3:
                    self.fold_progress = 1.0 if self.yaw_mode == 2 else 0.0
                    self.fold_state = FOLD_FOLDED if self.yaw_mode == 2 else FOLD_UNFOLDED
                elif self.yaw_mode == 2:
                    self.fold_progress = min(1.0, self.fold_progress + dt / self.fold_duration_s)
                    self.fold_state = FOLD_FOLDED if self.fold_progress >= 1.0 else FOLD_FOLDING
                else:
                    self.fold_progress = max(0.0, self.fold_progress - dt / self.fold_duration_s)
                    self.fold_state = FOLD_UNFOLDED if self.fold_progress <= 0.0 else FOLD_UNFOLDING

            online = self.state.online(now)
            if online != self.was_online:
                self.status.publish(Bool(data=online))
                self.was_online = online
            if online:
                self.angle.publish(Float32(data=self.state.measured_angle()))
                self.fold_pub.publish(UInt8(data=int(self.fold_state)))

        def publish_status_json(self):
            now = self._now_s()
            online = self.state.online(now)
            payload = {
                'transport': 'gazebo',
                'port': 'Gazebo Harmonic',
                'online': online,
                'pause_tx': self.pause_tx,
                'tx_frames': self.tx_frames,
                'rx_frames': self.rx_frames,
                'bad_crc': 0,
                'yaw_enc': round(float(self.state.measured_angle()), 4),
                'fold_state': int(self.fold_state),
                'fold_state_name': FOLD_STATE_NAMES.get(self.fold_state, 'UNKNOWN'),
            }
            self.status_json.publish(String(data=json.dumps(payload)))

        def tick(self):
            now = self._now_s()
            cmd = Twist()
            if self.pause_tx or self.fold_state == FOLD_FAULT:
                self.drive.publish(cmd)
                return
            cmd.linear.x, cmd.linear.y = self.state.output(now)
            # Clear angular.z on velocity watchdog expiry (Fix P0-5 #5!)
            wz_fresh = (
                self.last_wz_stamp is not None
                and 0.0 <= now - self.last_wz_stamp <= self.state.commands.vel_timeout
            )
            if self.state.online(now) and wz_fresh:
                if self.yaw_mode in (1, 2):
                    cmd.angular.z = max(-3.0, min(3.0, self.last_wz))
                elif self.yaw_mode == 0 and abs(self.free_spin_radps) > 1e-3:
                    cmd.angular.z = self.free_spin_radps
            self.drive.publish(cmd)

    rclpy.init(args=args)
    node = None
    try:
        node = ChassisSim()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.drive.publish(Twist())
            node.destroy_node()
        rclpy.try_shutdown()
