from unittest.mock import MagicMock

from autonomous_nav.twist_to_stamped import TwistToStamped
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Range


def test_forward_clearance():
    node = TwistToStamped.__new__(TwistToStamped)
    node.stop_mm = 140
    node.trigger_mm = 850
    node.speed = 0.08
    node.yaw = 0.4
    node.turn = 0
    node.ranges = dict.fromkeys(('front_left', 'front', 'front_right'), (0, 0))
    node.forward = False
    node.publisher = MagicMock()
    node.frame_id = 'base_footprint'
    node.get_clock = MagicMock()
    node.get_clock().now().to_msg.return_value = Range().header.stamp

    def speed():
        return node.publisher.publish.call_args.args[0].twist.linear.x

    command = Twist()
    command.linear.x = 0.1
    node.twist_callback(command)
    assert speed() == 0.0
    reading = Range(min_range=0.02, max_range=4.0, range=1.0)
    for side in node.ranges:
        node.range_callback(side, reading)
    node.twist_callback(command)
    assert speed() == 0.1
    reading.range = 0.85000002384  # float32 at 850 mm
    node.range_callback('front_left', reading)
    node.twist_callback(command)
    assert speed() == 0.08
    assert node.publisher.publish.call_args.args[0].twist.angular.z == -0.4
    reading.range = 0.14
    node.range_callback('front_left', reading)
    assert speed() == 0.0
    reading.range = 1.0
    node.range_callback('front_left', reading)
    assert speed() == 0.0
    node.twist_callback(command)
    assert speed() == 0.1
    node.ranges['front'] = (1000, -1)
    node.check_clearance()
    assert speed() == 0.0
    command.linear.x = -0.1
    node.twist_callback(command)
    assert speed() == -0.1


def test_center_obstacle_and_blocked_sides():
    node = TwistToStamped.__new__(TwistToStamped)
    node.stop_mm = 140
    node.trigger_mm = 850
    node.forward = False
    node.turn = 0
    node.ranges = {}
    for side, distance in [('front_left', 1.5), ('front', 0.85), ('front_right', 1.0)]:
        node.range_callback(side, Range(min_range=0.02, max_range=4.0, range=distance))
    assert node.direction() == 1
    node.range_callback('front_left', Range(max_range=4.0, range=0.5))
    assert node.direction() == -1
    node.range_callback('front_right', Range(max_range=4.0, range=0.7))
    assert node.direction() is None
    node.range_callback('front_left', Range(max_range=4.0, range=float('nan')))
    assert node.direction() is None


def test_tof_contributes_to_steering():
    node = TwistToStamped.__new__(TwistToStamped)
    node.stop_mm = 140
    node.trigger_mm = 850
    node.forward = False
    node.turn = 0
    node.ranges = {}
    for side in ('front_left', 'front', 'front_right'):
        node.range_callback(side, Range(max_range=4.0, range=1.0))
    node.range_callback('tof', Range(max_range=2.0, range=0.85))
    assert node.direction() == 1
    node.range_callback('tof', Range(max_range=2.0, range=0.14))
    assert node.direction() is None
