"""Exercise the actual single-input subscription and PointCloud2 data contract."""
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

from lidar_fusion.merge_node import FIELDS, Input, MergeNode, filter_isolated_flying_points


def cloud(rows, timed=False, frame='mid360_link'):
    fields = FIELDS[:3] + ([PointField(name='time', offset=12,
                                     datatype=PointField.FLOAT64, count=1)] if timed else [])
    header = Header(frame_id=frame)
    header.stamp.sec, header.stamp.nanosec = 10, 250_000_000
    return point_cloud2.create_cloud(header, fields, rows)


def source(field='', scale=1., absolute=False):
    value = Input.__new__(Input)
    value.topic = 'primary/points'
    value.time_field, value.time_scale, value.time_absolute = field, scale, absolute
    return value


@pytest.fixture
def node():
    config = Path(__file__).resolve().parents[1]/'config/example.yaml'
    rclpy.init(args=['--ros-args', '--params-file', str(config), '-p', 'dual:=false'])
    value = MergeNode()
    try:
        yield value
    finally:
        value.destroy_node()
        rclpy.shutdown()


def test_single_input_does_not_subscribe_to_secondary(node):
    subscriptions = dict(node.get_subscriber_names_and_types_by_node(node.get_name(), '/'))
    assert '/primary/points' in subscriptions
    assert '/secondary/points' not in subscriptions
    assert len(node.inputs) == 1


def test_simultaneous_scan_uses_header_stamp_and_removes_nonfinite_points():
    xyz, stamps = source().read(cloud([(1., 2., 3.), (math.nan, 0., 0.), (math.inf, 0., 0.)]))
    np.testing.assert_allclose(xyz, [[1., 2., 3.]])
    np.testing.assert_array_equal(stamps, [10_250_000_000])


@pytest.mark.parametrize('absolute,values,expected', [
    (False, [0., 100.], [10_250_000_000, 10_250_100_000]),
    (True, [10_250_000., 10_250_100.], [10_250_000_000, 10_250_100_000]),
])
def test_per_point_microseconds_become_absolute_nanoseconds(absolute, values, expected):
    msg = cloud([(1., 0., 0., values[0]), (2., 0., 0., values[1])], timed=True)
    _, stamps = source('time', 1e-6, absolute).read(msg)
    np.testing.assert_array_equal(stamps, expected)


def test_configured_time_field_must_exist():
    with pytest.raises(ValueError, match='has no point time field'):
        source('time').read(cloud([(1., 0., 0.)]))


def test_extrinsic_rotation_translation_and_body_range_filter(node):
    transform = TransformStamped()
    transform.transform.translation.x = 2.
    transform.transform.rotation.z = math.sin(math.pi/4)
    transform.transform.rotation.w = math.cos(math.pi/4)
    node.tf_buffer.lookup_transform = lambda *_: transform
    node.min_range = .5
    xyz, stamps = node.in_output_frame(source(), cloud([(.1, 0., 0.), (1., 0., 0.)], frame='sensor'))
    np.testing.assert_allclose(xyz, [[2., 1., 0.]], atol=1e-7)
    np.testing.assert_array_equal(stamps, [10_250_000_000])


def test_single_scan_publishes_earliest_time_and_nonnegative_offsets(node):
    node.inputs = [source('time', 1e-6)]
    output = []
    node.pub = SimpleNamespace(publish=output.append)
    node.on_clouds(cloud([(1., 0., 0., 100.), (2., 0., 0., 0.)], timed=True))
    assert len(output) == 1
    msg = output[0]
    assert msg.header.frame_id == node.output_frame
    assert (msg.header.stamp.sec, msg.header.stamp.nanosec) == (10, 250_000_000)
    points = point_cloud2.read_points(msg)
    np.testing.assert_allclose(points['x'], [1., 2.])
    np.testing.assert_array_equal(points['offset_time'], [100_000, 0])


def test_all_body_points_produce_no_output(node):
    node.min_range = .5
    output = []
    node.pub = SimpleNamespace(publish=output.append)
    node.on_clouds(cloud([(.1, 0., 0.)]))
    assert output == []


def test_nonfinite_and_outlier_timestamps_do_not_crash_or_overflow(node):
    # Regression: NaN/Inf per-point timestamp must be filtered cleanly; outlier t=0 must not overflow uint32 offset_time!
    xyz, stamps = source('time', 1e-6, False).read(cloud([
        (1., 0., 0., 100.),
        (2., 0., 0., math.nan),
        (3., 0., 0., math.inf),
    ], timed=True))
    np.testing.assert_allclose(xyz, [[1., 0., 0.]])
    np.testing.assert_array_equal(stamps, [10_250_100_000])

    node.inputs = [source('time', 1.0, True)]
    output = []
    node.pub = SimpleNamespace(publish=output.append)
    # 3 normal points around t=1000.0s + 1 glitch point at t=0.0s (> uint32 max span of 4.29s!)
    node.on_clouds(cloud([
        (1., 0., 0., 1000.00),
        (2., 0., 0., 1000.02),
        (3., 0., 0., 1000.05),
        (4., 0., 0., 0.00),
    ], timed=True))
    assert len(output) == 1
    pts = point_cloud2.read_points(output[0])
    assert len(pts) == 3
    np.testing.assert_array_equal(pts['offset_time'], [0, 20_000_000, 50_000_000])


def test_livox_tag_filtering_drops_noise_and_bad_multireturn():
    fields = FIELDS[:3] + [
        PointField(name='tag', offset=12, datatype=PointField.UINT8, count=1),
    ]
    header = Header(frame_id='mid360_link')
    header.stamp.sec, header.stamp.nanosec = 10, 0
    rows = [
        (1.0, 0.0, 0.5, 0x00),  # valid clean
        (2.0, 0.0, 0.5, 0x10),  # valid moderate
        (3.0, 0.0, 0.5, 0x20),  # bad confidence/multi-return -> drop
        (4.0, 0.0, 0.5, 0x30),  # bad confidence -> drop
        (5.0, 0.0, 0.5, 0x04),  # spatial noise bit -> drop
        (6.0, 0.0, 0.5, 0x18),  # spatial noise bit with 0x10 -> drop
    ]
    msg = point_cloud2.create_cloud(header, fields, rows)
    xyz, _ = source().read(msg)
    np.testing.assert_allclose(xyz[:, 0], [1.0, 2.0])


def test_max_range_and_isolated_flying_point_filter_preserve_sparse_walls(node):
    node.min_range = 0.3
    node.max_range = 40.0
    # 70 low wall points + 10 high stadium roof points at z=8.0m (proving zero height clipping),
    # plus 1 isolated flying dust point at (2.0, 0.0, 0.5) and 1 out-of-range point at (45.0, 0.0, 0.5).
    rows = []
    for i in range(70):
        y = -3.5 + 0.1 * i
        rows.append((10.0, y, 0.2 + 0.05 * (i % 5)))
    for i in range(10):
        rows.append((10.0, -1.0 + 0.2 * i, 8.0))
    rows.insert(40, (2.0, 0.0, 0.5))   # isolated extreme range jump!
    rows.append((45.0, 0.0, 0.5))      # exceeds max_range=40m!
    xyz, _ = node.in_output_frame(source(), cloud(rows))
    assert len(xyz) == 80
    assert np.all(np.linalg.norm(xyz, axis=1) <= 40.0)
    assert np.max(xyz[:, 2]) > 7.5  # never clips height!
    assert not np.any(np.isclose(xyz[:, 0], 2.0))


def test_dual_mode_secondary_watchdog_publishes_when_primary_drops():
    config = Path(__file__).resolve().parents[1] / 'config/example.yaml'
    rclpy.init(args=['--ros-args', '--params-file', str(config), '-p', 'dual:=true'])
    dual_node = MergeNode()
    try:
        output = []
        dual_node.pub = SimpleNamespace(publish=output.append)
        dual_node._last_sync_mono -= 1.0  # simulate >0.5s since last sync
        dual_node._last_primary_mono = 0.0  # primary absent/timed out
        dual_node._on_secondary_watchdog(cloud([(2.0, 0.0, 0.5)], frame='mid360_link'))
        assert len(output) == 1
        pts = point_cloud2.read_points(output[0])
        np.testing.assert_allclose(pts['x'], [2.0])
    finally:
        dual_node.destroy_node()
        rclpy.shutdown()
