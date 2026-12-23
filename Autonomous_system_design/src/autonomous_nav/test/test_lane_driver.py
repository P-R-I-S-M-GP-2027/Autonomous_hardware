import math
from unittest.mock import MagicMock

from autonomous_nav import lane_driver
from autonomous_nav.lane_driver import LaneDriver
from autonomous_nav.lane_vision import LaneVision
import cv2
from geometry_msgs.msg import Vector3Stamped
import numpy as np
import pytest
from sensor_msgs.msg import CompressedImage, Range


def driver():
    node = LaneDriver.__new__(LaneDriver)
    node.cfg = {
        'roi_top_ratio': 0.55, 'roi_bottom_ratio': 0.8, 'tape_max_sat': 80,
        'black_gray_thresh': 75, 'min_tape_height_ratio': 0.45,
        'min_tape_width_px': 12, 'max_tape_width_px': 110,
        'min_lane_width_px': 220.0, 'max_lane_width_px': 540.0,
        'emergency_stop_dist': 0.14,
    }
    return node


def test_camera():
    node = driver()
    assert math.isnan(LaneVision.error_px(node, CompressedImage()))
    frame = np.full((240, 320, 3), 255, dtype=np.uint8)

    def detect():
        jpeg = cv2.imencode('.jpg', frame)[1].tobytes()
        return LaneVision.error_px(node, CompressedImage(data=jpeg))

    assert math.isnan(detect())
    frame[:, 20:36] = 0
    assert math.isnan(detect())
    frame[:, 234:250] = 0
    assert detect() > 0


@pytest.mark.parametrize('distance', [0.14, 0.01, float('inf'), float('nan'), 4.1])
def test_unsafe_range(distance):
    assert not driver().clear(Range(min_range=0.02, max_range=4.0, range=distance))


def test_stale_input_stops_immediately():
    node = driver()
    node.deadlines = {'tof': 100}
    node.output = MagicMock()
    node.get_clock = MagicMock()
    node.get_clock().now().nanoseconds = 10**9
    node.receive('tof', node.clear, Range(range=1.0, max_range=4.0))
    assert node.deadlines['tof'] == 0
    assert node.output.publish.call_args.args[0].linear.x == 0


def test_remote_measurement():
    node = driver()
    node.output = MagicMock()
    node.deadlines = {'camera': 0}
    node.get_clock = MagicMock()
    node.get_clock().now().nanoseconds = 10**9
    msg = Vector3Stamped()
    msg.header.stamp.sec = 1
    msg.vector.x = 25.0
    node.receive('camera', node.camera, msg)
    assert node.error == 25.0
    assert node.deadlines['camera'] > 0
    msg.vector.x = math.nan
    node.receive('camera', node.camera, msg)
    assert node.deadlines['camera'] == 0
    msg.vector.x = 0.0
    for stamp in (0, 2):
        msg.header.stamp.sec = stamp
        node.receive('camera', node.camera, msg)
        assert node.deadlines['camera'] == 0
    assert node.output.publish.call_count == 3


@pytest.mark.parametrize('context_alive', [False, True])
def test_shutdown_publish_race(monkeypatch, context_alive):
    ros = MagicMock()
    ros.ok.side_effect = [True, context_alive]
    node = MagicMock()
    error = lane_driver._rclpy.RCLError
    node.output.publish.side_effect = error('publish failed')
    monkeypatch.setattr(lane_driver, 'rclpy', ros)
    monkeypatch.setattr(lane_driver, 'LaneDriver', lambda: node)
    if context_alive:
        with pytest.raises(error):
            lane_driver.main()
    else:
        lane_driver.main()
    assert node.output.publish.call_args.args[0].linear.x == 0.0
    node.destroy_node.assert_called_once()
    ros.try_shutdown.assert_called_once()
