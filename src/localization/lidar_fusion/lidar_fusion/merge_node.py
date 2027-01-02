"""把主雷达与可选副雷达点云合并为带逐点时间的单一 PointCloud2。

话题（固定相对名，由 launch 重映射接线）：
    primary/points    主雷达点云（订阅）
    secondary/points  副雷达点云（订阅，仅 dual=true）
    lidar/points      合并点云（发布），字段 x y z offset_time(uint32, ns，相对合并帧头)

参数全部必填、无默认值：dual 由 launch 给出，其余来自参数文件。
外参只从 tf2 读取（即 URDF / robot_state_publisher），本节点不保存任何数值。

逐点时间（每路单独配置 <prefix>.time_field / .time_scale / .time_absolute）：
  - time_field 为空：整帧点都取帧头时间（Gazebo gpu_lidar 同一时刻渲染）；
  - 否则读该字段，乘 time_scale 换算为秒，time_absolute=false 时再加上帧头时间。
输出帧头取所有输入点中最早的时刻，保证 offset_time 非负。
"""
import sys
import time

import message_filters
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.logging import get_logger
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener

FIELDS = [PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
          PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
          PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
          PointField(name='offset_time', offset=12, datatype=PointField.UINT32, count=1)]
DTYPE = np.dtype([('x', np.float32), ('y', np.float32), ('z', np.float32),
                  ('offset_time', np.uint32)])


# 大点云在 best-effort 下会因 UDP 分片丢帧：ros_gz_bridge 发布端为 RELIABLE，
# 这里订阅/发布都用 RELIABLE，深度 5 保证只积压最新几帧。
QOS = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)


class MissingParameter(RuntimeError):
    pass


def required(node, name, ptype):
    """声明一个无默认值的必填参数；参数文件 / launch 未给出时报错退出。

    按类型声明（而非按默认值推断），因此 yaml 里的空字符串 '' 也能被接受。
    """
    value = node.declare_parameter(name, ptype).value
    if value is None:
        raise MissingParameter(
            '%s: required parameter %r (%s) is not set; supply it via the params file '
            '(--ros-args --params-file ...) or launch' % (node.get_name(), name, ptype.name))
    return value


def run(node_class):
    """节点入口：缺参数时打印清晰错误并以非零码退出。"""
    rclpy.init()
    try:
        node = node_class()
    except MissingParameter as error:
        get_logger(node_class.__name__).fatal(str(error))
        rclpy.try_shutdown()
        sys.exit(1)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def matrix_of(transform):
    """geometry_msgs/Transform 转 4×4 齐次矩阵。"""
    q, t = transform.rotation, transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    m = np.eye(4)
    m[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    m[:3, 3] = [t.x, t.y, t.z]
    return m


class Input:
    """一路输入的逐点时间约定。"""

    def __init__(self, node, prefix):
        self.topic = prefix + '/points'
        self.time_field = required(node, prefix + '.time_field', Parameter.Type.STRING)
        self.time_scale = required(node, prefix + '.time_scale', Parameter.Type.DOUBLE)
        self.time_absolute = required(node, prefix + '.time_absolute', Parameter.Type.BOOL)

    def read(self, cloud):
        """返回有限点的 N×3 坐标与绝对时间（ns，int64），并按 Livox tag 剔除噪点与异常多回波。"""
        names = [f.name for f in cloud.fields]
        timed = bool(self.time_field)
        if timed and self.time_field not in names:
            raise ValueError('%s has no point time field %r (fields %s)'
                             % (self.topic, self.time_field, names))
        has_tag = 'tag' in names
        fields = ('x', 'y', 'z') + ((self.time_field,) if timed else ()) + (('tag',) if has_tag else ())
        points = point_cloud2.read_points(cloud, field_names=fields, skip_nans=True)
        if len(points) == 0:
            return np.empty((0, 3), dtype=np.float64), np.empty((0,), dtype=np.int64)
        xyz = np.stack([points['x'], points['y'], points['z']], axis=-1).astype(np.float64)
        base = stamp_ns(cloud.header.stamp)
        keep = np.isfinite(xyz).all(axis=1)
        if has_tag:
            tags = np.asarray(points['tag'], dtype=np.uint8)
            # Livox MID-360 tag layout:
            #   bits 4..5 (0x30): confidence/return status (0x00 and 0x10 valid; 0x20/0x30 noise/invalid)
            #   bits 2..3 (0x0C): spatial noise flag (0x00 clean; non-zero dust/atmosphere/flying noise)
            keep &= (((tags & 0x30) == 0x00) | ((tags & 0x30) == 0x10)) & ((tags & 0x0C) == 0x00)
        if timed:
            t_raw = points[self.time_field].astype(np.float64) * self.time_scale * 1e9
            keep &= np.isfinite(t_raw)
            xyz = xyz[keep]
            t = np.round(t_raw[keep]).astype(np.int64) + (0 if self.time_absolute else base)
        else:
            xyz = xyz[keep]
            t = np.full(len(xyz), base, dtype=np.int64)
        return xyz, t


def _isolated_in_voxel_grid(xyz, cell_size, offset):
    """Return boolean mask of points that are the sole occupant of their 3D voxel cell."""
    coords = np.floor((xyz + offset) / cell_size).astype(np.int64)
    bias = 1 << 20
    keys = ((coords[:, 0] + bias) << 42) | ((coords[:, 1] + bias) << 21) | (coords[:, 2] + bias)
    order = np.argsort(keys, kind='quicksort')
    sorted_keys = keys[order]
    iso_sorted = np.ones(len(sorted_keys), dtype=bool)
    if len(sorted_keys) > 1:
        same = sorted_keys[1:] == sorted_keys[:-1]
        iso_sorted[:-1] &= ~same
        iso_sorted[1:] &= ~same
    iso = np.empty(len(sorted_keys), dtype=bool)
    iso[order] = iso_sorted
    return iso


def filter_isolated_flying_points(xyz, ranges, min_points=64, cell_size=0.50):
    """Reject clearly spurious isolated flying points without clipping height/ROI or sparse walls.

    A point is rejected ONLY if:
      1. It exhibits an extreme range jump (> max(0.80m, 15% * r)) from both immediate neighbors
         (i-1, i+1) AND same-channel 4-stride neighbors (i-4, i+4 for Livox interleaved packets), AND
      2. It is completely isolated in 3D in both an unshifted and half-shifted 0.50m voxel grid.
    """
    n = len(xyz)
    if n < min_points:
        return np.ones(n, dtype=bool)
    jump_thresh = np.maximum(0.80, 0.15 * ranges)
    jump_cand = np.zeros(n, dtype=bool)
    dr1 = np.abs(ranges[1:] - ranges[:-1])
    jump_cand[1:-1] = (dr1[:-1] > jump_thresh[1:-1]) & (dr1[1:] > jump_thresh[1:-1])
    jump_cand[0] = dr1[0] > jump_thresh[0]
    jump_cand[-1] = dr1[-1] > jump_thresh[-1]
    if n > 8:
        dr4 = np.abs(ranges[4:] - ranges[:-4])
        jump_cand[4:-4] &= (dr4[:-4] > jump_thresh[4:-4]) & (dr4[4:] > jump_thresh[4:-4])
    if not np.any(jump_cand):
        return np.ones(n, dtype=bool)
    iso_a = _isolated_in_voxel_grid(xyz, cell_size, 0.0)
    if not np.any(jump_cand & iso_a):
        return np.ones(n, dtype=bool)
    iso_b = _isolated_in_voxel_grid(xyz, cell_size, 0.5 * cell_size)
    return ~(jump_cand & iso_a & iso_b)


class MergeNode(Node):
    _FALLBACK_TIMEOUT_S = 0.5
    _MAX_SPAN_NS = 4_000_000_000  # 4.0s (< uint32 max 4.29s)

    def __init__(self):
        super().__init__('lidar_merge')
        dual = required(self, 'dual', Parameter.Type.BOOL)
        # secondary.* 总是必填（参数文件对单/双雷达一致），单雷达时只是不订阅
        primary, secondary = Input(self, 'primary'), Input(self, 'secondary')
        self.inputs = [primary, secondary] if dual else [primary]
        self.output_frame = required(self, 'output_frame', Parameter.Type.STRING)
        self.min_range = required(self, 'min_range', Parameter.Type.DOUBLE)
        self.max_range = float(self.declare_parameter('max_range', 40.0).value)
        if not np.isfinite(self.max_range) or self.max_range <= self.min_range:
            raise ValueError('max_range (%.3f) must be finite and greater than min_range (%.3f)'
                             % (self.max_range, self.min_range))
        slop = required(self, 'sync_slop', Parameter.Type.DOUBLE)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(PointCloud2, 'lidar/points', QOS)
        self._last_sync_mono = time.monotonic()
        self._last_primary_mono = 0.0
        self._last_secondary_mono = 0.0

        if len(self.inputs) == 2:
            subs = [message_filters.Subscriber(self, PointCloud2, i.topic, qos_profile=QOS)
                    for i in self.inputs]
            self.sync = message_filters.ApproximateTimeSynchronizer(subs, 10, slop)
            self.sync.registerCallback(self.on_clouds)
            # Symmetric dual-LiDAR resilience watchdogs: if either lidar drops > 0.5s,
            # the surviving lidar continues feeding /lidar/points without total blackout.
            subs[0].registerCallback(self._on_primary_watchdog)
            subs[1].registerCallback(self._on_secondary_watchdog)
        else:
            self.create_subscription(PointCloud2, self.inputs[0].topic, self.on_clouds, QOS)
        self.get_logger().info('merging %s -> %s (frame %s, range=[%.2f, %.1f]m)' % (
            ' + '.join(self.resolve_topic_name(i.topic) for i in self.inputs),
            self.pub.topic_name, self.output_frame, self.min_range, self.max_range))

    def _publish_solo(self, index, cloud, label):
        self.get_logger().warn(
            '%s lidar timed out (>%.1fs); publishing %s-only cloud'
            % (label, self._FALLBACK_TIMEOUT_S, 'primary' if index == 0 else 'secondary'),
            throttle_duration_sec=2.0,
        )
        try:
            part = self.in_output_frame(self.inputs[index], cloud)
        except TransformException as error:
            self.get_logger().warn('waiting for TF: %s' % error, throttle_duration_sec=2.0)
            return
        except ValueError as error:
            self.get_logger().error(str(error), throttle_duration_sec=2.0)
            return
        self._publish_merged([part], cloud.header)

    def _on_primary_watchdog(self, primary_cloud):
        now = time.monotonic()
        self._last_primary_mono = now
        if now - self._last_sync_mono <= self._FALLBACK_TIMEOUT_S:
            return
        self._publish_solo(0, primary_cloud, 'secondary')

    def _on_secondary_watchdog(self, secondary_cloud):
        now = time.monotonic()
        self._last_secondary_mono = now
        if now - self._last_sync_mono <= self._FALLBACK_TIMEOUT_S:
            return
        # If primary is still alive (just unsynchronized > slop), primary watchdog owns output so
        # we never interleave conflicting timestamps from both lidars.
        if self._last_primary_mono > 0.0 and (now - self._last_primary_mono) <= self._FALLBACK_TIMEOUT_S:
            return
        self._publish_solo(1, secondary_cloud, 'primary')

    def in_output_frame(self, source, cloud):
        """按 tf2 把点云变换到输出坐标系，剔除近/超距与孤立飞点（绝不裁剪高度或 ROI）。"""
        xyz, t = source.read(cloud)
        if not len(xyz):
            return xyz, t
        ranges = np.linalg.norm(xyz, axis=1)
        keep = (ranges >= self.min_range) & (ranges <= self.max_range)
        xyz, t, ranges = xyz[keep], t[keep], ranges[keep]
        if len(xyz):
            clean = filter_isolated_flying_points(xyz, ranges)
            xyz, t = xyz[clean], t[clean]
        if len(xyz) and cloud.header.frame_id != self.output_frame:
            m = matrix_of(self.tf_buffer.lookup_transform(
                self.output_frame, cloud.header.frame_id, Time()).transform)
            xyz = xyz @ m[:3, :3].T + m[:3, 3]
        return xyz, t

    def _publish_merged(self, parts, template_header):
        xyz = np.concatenate([p[0] for p in parts])
        t = np.concatenate([p[1] for p in parts])
        if not len(t):
            return
        # Guard against outlier point timestamps (e.g. timestamp==0 hardware glitch) overflowing uint32 offset_time.
        if int(t.max() - t.min()) > self._MAX_SPAN_NS:
            med = int(np.median(t))
            valid_t = np.abs(t - med) <= 2_000_000_000
            dropped = int(len(t) - np.count_nonzero(valid_t))
            if dropped > 0:
                self.get_logger().warn(
                    'dropped %d point(s) with outlier timestamps (>2s from scan median)' % dropped,
                    throttle_duration_sec=2.0,
                )
            xyz, t = xyz[valid_t], t[valid_t]
            if not len(t):
                return
        base = max(0, int(t.min()))
        offsets = np.clip(t - base, 0, 0xFFFFFFFF).astype(np.uint32)
        out = np.empty(len(t), dtype=DTYPE)
        out['x'], out['y'], out['z'] = xyz.T
        out['offset_time'] = offsets
        header = template_header
        header.frame_id = self.output_frame
        header.stamp.sec, header.stamp.nanosec = divmod(base, 1_000_000_000)
        self.pub.publish(point_cloud2.create_cloud(header, FIELDS, out))

    def on_clouds(self, *clouds):
        if len(clouds) == 2:
            now = time.monotonic()
            self._last_sync_mono = now
            self._last_primary_mono = now
            self._last_secondary_mono = now
        try:
            parts = [self.in_output_frame(i, c) for i, c in zip(self.inputs, clouds)]
        except TransformException as error:
            self.get_logger().warn('waiting for TF: %s' % error, throttle_duration_sec=2.0)
            return
        except ValueError as error:
            self.get_logger().error(str(error), throttle_duration_sec=2.0)
            return
        self._publish_merged(parts, clouds[0].header)


def main():
    run(MergeNode)
