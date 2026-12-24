import signal

from geometry_msgs.msg import Twist, TwistStamped
import rclpy
from rclpy.node import Node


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

        self.subscription = self.create_subscription(
            Twist,
            input_topic,
            self.twist_callback,
            10
        )

        self.get_logger().info(
            f'Listening: {input_topic} | Publishing: {output_topic}'
        )

    def twist_callback(self, msg):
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
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        # Ctrl+C arrives from the terminal and from ros2 launch. Finish cleanup once.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
