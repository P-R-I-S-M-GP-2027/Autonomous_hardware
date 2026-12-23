"""Opt-in lane following for the physical robot's compressed camera and ROS ranges."""

from functools import partial
import math
import time

import cv2
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Imu, Range


def lane_error(image, params):
    """Measure two dark tape edges in the configuration's 640-pixel coordinates."""
    if image is None:
        return None
    frame = cv2.resize(image, (640, 480))
    roi = frame[int(480 * params['roi_top_ratio']):int(480 * params['roi_bottom_ratio'])]
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 0, 0), (179, params['tape_max_sat'], params['black_gray_thresh']))
    columns = np.mean(mask > 0, axis=0) >= params['min_tape_height_ratio']
    edges = np.flatnonzero(np.diff(np.r_[False, columns, False]))
    centers = [(a + b) / 2 for a, b in edges.reshape(-1, 2)
               if params['min_tape_width_px'] <= b - a <= params['max_tape_width_px']]
    if len(centers) != 2 or not centers[0] < 320 < centers[1]:
        return None
    width = centers[1] - centers[0]
    if params['min_lane_width_px'] <= width <= params['max_lane_width_px']:
        return 320 - sum(centers) / 2
    return None


class LaneDriver(Node):
    """Publish zero on missing input, including during startup and reacquisition."""

    def __init__(self):
        super().__init__('lane_follower_node')
        defaults = {
            'roi_top_ratio': 0.55, 'roi_bottom_ratio': 0.80, 'tape_max_sat': 80,
            'black_gray_thresh': 75, 'min_tape_height_ratio': 0.45,
            'min_tape_width_px': 12, 'max_tape_width_px': 110,
            'min_lane_width_px': 220.0, 'max_lane_width_px': 540.0,
            'kp_px': 0.0045, 'max_angular': 1.2, 'startup_delay': 2.0,
            'emergency_stop_dist': 0.14, 'track_length_m': 8.7,
            'drive_speed': 0.08,
        }
        self.cfg = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        if not (0 < self.cfg['drive_speed'] <= 0.14 and self.cfg['startup_delay'] >= 0
                and 0 <= self.cfg['roi_top_ratio'] < self.cfg['roi_bottom_ratio'] <= 1):
            raise ValueError('Invalid lane speed, startup delay or camera ROI')
        self.output = self.create_publisher(
            Twist, self.declare_parameter('cmd_vel_topic', '/cmd_vel').value, 1)
        self.deadlines = {}
        self.ready_since = None
        self.origin = None
        self.finished = False
        self.error = None
        self.watch('camera', CompressedImage, '/camera/image_raw/compressed', self.camera)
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
        if 0 <= age < timeout and validate(msg):
            self.deadlines[key] = received + timeout - age
        else:
            self.deadlines[key] = 0.0
            self.ready_since = None
            self.output.publish(Twist())

    def camera(self, msg):
        try:
            frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        except (ValueError, cv2.error):
            return False
        self.error = lane_error(frame, self.cfg)
        return self.error is not None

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
        if rclpy.ok():
            node.output.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()
