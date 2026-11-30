"""Regression checks for the feedback between SLAM and rack masking."""
import math
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip('rclpy')
from geometry_msgs.msg import TransformStamped
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformException

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2_ws/src/jar_navigation'))
from jar_navigation.slam_scan_adapter import SlamScanAdapter


def transform(seconds, x, y, yaw):
    msg = TransformStamped()
    msg.header.stamp = Time(seconds=seconds).to_msg()
    msg.transform.translation.x = x
    msg.transform.translation.y = y
    msg.transform.rotation.z = math.sin(yaw / 2)
    msg.transform.rotation.w = math.cos(yaw / 2)
    return msg


@pytest.mark.parametrize('last_correction, masked', [(1.7, True), (1.0, False)])
def test_scan_reaches_slam_when_map_tf_is_behind(last_correction, masked):
    scan = LaserScan()
    scan.header.frame_id = 'laser'
    scan.header.stamp = Time(seconds=2).to_msg()
    scan.angle_increment = 2 * math.pi / 360
    scan.range_min = .05
    scan.range_max = 10.
    scan.ranges = [1.] * 360

    def lookup(target, source, stamp):
        if (target, source) == ('map', 'laser'):
            raise TransformException('map TF has not reached the scan stamp')
        if (target, source) == ('map', 'odom'):
            assert stamp.nanoseconds == 0
            return transform(last_correction, 0., 0., math.pi / 2)
        assert (target, source, stamp.nanoseconds) == ('odom', 'laser', 2_000_000_000)
        return transform(2., 1., 0., 0.)

    adapter = SimpleNamespace(
        drop_rate=0., field={}, has_map_tf=True, racks=[(0., 2., 0.)],
        tf=SimpleNamespace(lookup_transform=lookup), pose=SlamScanAdapter.pose,
        publisher=Mock(), get_logger=Mock(),
    )
    adapter.rack_mask_pose = lambda frame, stamp: SlamScanAdapter.rack_mask_pose(adapter, frame, stamp)
    SlamScanAdapter.on_scan(adapter, scan)

    adapter.publisher.publish.assert_called_once()
    forwarded = adapter.publisher.publish.call_args.args[0]
    assert len(forwarded.ranges) == 450
    assert forwarded.header.stamp == scan.header.stamp
    assert math.isnan(forwarded.ranges[0]) == masked
    assert scan.ranges[0] == 1.
