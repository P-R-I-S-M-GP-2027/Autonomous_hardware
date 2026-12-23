"""Opt-in lane following for the robot using a laptop lane offset and local ROS sensors."""

from functools import partial
import math
import time

from geometry_msgs.msg import Twist, Vector3Stamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, Range


class LaneDriver(Node):
    """Publish zero on missing input, including during startup and reacquisition."""

    def __init__(self):
        super().__init__('lane_follower_node')
        defaults = {
            'kp_px': 0.0045, 'max_angular': 1.2, 'startup_delay': 2.0,
            'emergency_stop_dist': 0.14, 'track_length_m': 8.7,
            'drive_speed': 0.08,
        }
        self.cfg = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        if not (0 < self.cfg['drive_speed'] <= 0.14 and self.cfg['startup_delay'] >= 0):
            raise ValueError('Invalid lane speed or startup delay')
        self.output = self.create_publisher(
            Twist, self.declare_parameter('cmd_vel_topic', '/cmd_vel').value, 1)
        self.deadlines = {}
        self.ready_since = None
        self.origin = None
        self.finished = False
        self.error = None
        self.watch('camera', Vector3Stamped, '/lane/offset_px', self.camera)
        self.watch('pose', Odometry, '/odometry/filtered', self.pose)
        self.watch('wheel', Odometry, '/odom', self.wheel)
        self.watch('imu', Imu, '/imu', lambda m: math.isfinite(m.angular_velocity.z))
        for topic in ('/tof/range', '/ultrasound/front_left', '/ultrasound/front',
                      '/ultrasound/front_right'):
            self.watch(topic, Range, topic, self.clear)
        self.create_timer(0.05, self.control)

    def watch(self, key, kind, topic, validate):
        self.deadlines[key] = 0.0
        self.create_subscription(kind, topic, partial(self.receive, key, validate),
                                 qos_profile_sensor_data)

    def receive(self, key, validate, msg):
        stamp = msg.header.stamp
        age = (self.get_clock().now().nanoseconds - stamp.sec * 10**9 - stamp.nanosec) / 1e9
        timeout = 0.6 if key.startswith('/ultrasound') else 0.4
        received = time.monotonic()
        # Allow small clock offsets between hosts without extending the deadline.
        earliest = -0.05 if key == 'camera' else 0.0
        if earliest <= age < timeout and validate(msg):
            self.deadlines[key] = received + timeout - max(0.0, age)
        else:
            self.deadlines[key] = 0.0
            self.ready_since = None
            self.output.publish(Twist())

    def camera(self, msg):
        self.error = msg.vector.x
        return math.isfinite(self.error) and abs(self.error) <= 320

    def pose(self, msg):
        pose = msg.pose.pose
        q = pose.orientation
        x, y = pose.position.x, pose.position.y
        if not (math.isfinite(x) and math.isfinite(y) and
                0.99 < math.hypot(q.x, q.y, q.z, q.w) < 1.01):
            return False
        if self.origin is None:
            self.origin = (x, y)
        if math.dist(self.origin, (x, y)) >= self.cfg['track_length_m']:
            self.finished = True
        return True

    def wheel(self, msg):
        return math.isfinite(msg.twist.twist.linear.x)

    def clear(self, msg):
        return (math.isfinite(msg.range) and msg.min_range <= msg.range <= msg.max_range
                and msg.range > self.cfg['emergency_stop_dist'] + 1e-7)

    def control(self):
        now = time.monotonic()
        cmd = Twist()
        if self.finished or min(self.deadlines.values()) <= now:
            self.ready_since = None
        elif self.ready_since is None:
            self.ready_since = now
        elif now - self.ready_since >= self.cfg['startup_delay']:
            limit = self.cfg['max_angular']
            cmd.linear.x = self.cfg['drive_speed']
            cmd.angular.z = max(-limit, min(limit, self.cfg['kp_px'] * self.error))
        self.output.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = LaneDriver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            if rclpy.ok():
                node.output.publish(Twist())
        except _rclpy.RCLError:
            # SIGINT can invalidate the context between ok() and publish().
            if rclpy.ok():
                raise
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
