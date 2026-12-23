from copy import deepcopy
from functools import partial
import time

from geometry_msgs.msg import Twist, TwistStamped
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range


class TwistToStamped(Node):

    def __init__(self):
        super().__init__('twist_to_stamped')

        self.declare_parameter(
            'input_topic', '/cmd_vel_unstamped'
        )
        self.declare_parameter(
            'output_topic', '/diff_controller/cmd_vel'
        )
        self.declare_parameter(
            'frame_id', 'base_footprint'
        )

        input_topic = self.get_parameter(
            'input_topic'
        ).value

        output_topic = self.get_parameter(
            'output_topic'
        ).value

        self.frame_id = self.get_parameter(
            'frame_id'
        ).value

        self.publisher = self.create_publisher(
            TwistStamped,
            output_topic,
            10
        )

        self.stop_mm = self.declare_parameter('obstacle_stop_mm', 0).value
        self.trigger_mm = self.declare_parameter('obstacle_trigger_mm', 0).value
        self.speed = self.declare_parameter('avoidance_speed_m_s', 0.08).value
        self.yaw = self.declare_parameter('avoidance_yaw_rad_s', 0.4).value
        self.ranges = {}
        self.forward = False
        self.turn = 0
        if self.trigger_mm or self.stop_mm:
            if not (0 < self.stop_mm < self.trigger_mm and self.speed > 0 and self.yaw > 0):
                raise ValueError('Invalid avoidance thresholds or speeds')
            for side in ('front_left', 'front', 'front_right'):
                self.ranges[side] = (0, 0)
                self.create_subscription(
                    Range, '/ultrasound/' + side, partial(self.range_callback, side), 1)
            if self.declare_parameter('use_tof', False).value:
                self.ranges['tof'] = (0, 0)
                self.create_subscription(
                    Range, '/tof/range', partial(self.range_callback, 'tof'), 1)
            self.create_timer(0.05, self.check_clearance)

        self.subscription = self.create_subscription(
            Twist,
            input_topic,
            self.twist_callback,
            10
        )

        self.get_logger().info(
            f'Listening: {input_topic} | Publishing: {output_topic}'
        )

    def range_callback(self, side, msg):
        valid = msg.min_range <= msg.range <= msg.max_range
        # Round float32 ranges to micrometre precision at the threshold.
        mm = round(msg.range * 1000, 3) if valid else 0
        self.ranges[side] = (mm, time.monotonic())
        self.check_clearance()

    def direction(self):
        """Return 1 for left, -1 for right, 0 for passthrough or None for stop."""
        if not self.ranges:
            return 0
        now = time.monotonic()
        if any(mm <= self.stop_mm or now - stamp >= 0.6
               for mm, stamp in self.ranges.values()):
            return None
        left, center, right = (self.ranges[key][0] for key in
                               ('front_left', 'front', 'front_right'))
        if 'tof' in self.ranges:
            center = min(center, self.ranges['tof'][0])
        if min(left, center, right) > self.trigger_mm:
            return 0
        if max(left, right) <= self.trigger_mm:
            return None
        if min(left, right) > self.trigger_mm and self.turn:
            return self.turn
        return 1 if left >= right else -1

    def check_clearance(self):
        # Cancel an outdated command immediately. Only a fresh command can drive.
        if self.forward and self.direction() != self.turn:
            self.twist_callback(Twist())

    def twist_callback(self, msg):
        turn = self.direction() if msg.linear.x > 0 else 0
        if turn is None:
            msg = Twist()
        elif turn:
            msg = deepcopy(msg)
            msg.linear.x = min(msg.linear.x, self.speed)
            msg.angular.z = turn * self.yaw
        self.turn = turn or 0
        self.forward = msg.linear.x > 0
        stamped_msg = TwistStamped()

        stamped_msg.header.stamp = self.get_clock().now().to_msg()
        stamped_msg.header.frame_id = self.frame_id
        stamped_msg.twist = msg

        self.publisher.publish(stamped_msg)


def main(args=None):
    rclpy.init(args=args)

    node = TwistToStamped()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
