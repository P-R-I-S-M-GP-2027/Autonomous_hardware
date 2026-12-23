from unittest.mock import MagicMock

from autonomous_nav.lane_driver import LaneDriver
import cv2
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
    assert not node.camera(CompressedImage())
    frame = np.full((240, 320, 3), 255, dtype=np.uint8)

    def detect():
        return node.camera(CompressedImage(data=cv2.imencode('.jpg', frame)[1].tobytes()))

    assert not detect()
    frame[:, 20:36] = 0
    assert not detect()
    frame[:, 234:250] = 0
    assert detect()
    assert node.error > 0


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
