"""Decode camera JPEGs locally and send the acquisition-stamped lane offset."""

import math

import cv2
from geometry_msgs.msg import Vector3Stamped
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage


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


class LaneVision(Node):
    """Publish horizontal offset in pixels, with NaN for missing tape."""

    def __init__(self):
        super().__init__('lane_vision')
        defaults = {
            'roi_top_ratio': 0.55, 'roi_bottom_ratio': 0.80, 'tape_max_sat': 80,
            'black_gray_thresh': 75, 'min_tape_height_ratio': 0.45,
            'min_tape_width_px': 12, 'max_tape_width_px': 110,
            'min_lane_width_px': 220.0, 'max_lane_width_px': 540.0,
        }
        self.cfg = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        if not 0 <= self.cfg['roi_top_ratio'] < self.cfg['roi_bottom_ratio'] <= 1:
            raise ValueError('Invalid camera ROI')
        self.output = self.create_publisher(Vector3Stamped, '/lane/offset_px', 1)
        self.create_subscription(CompressedImage, '/camera/image_raw/compressed',
                                 self.process, qos_profile_sensor_data)

    def process(self, msg):
        result = Vector3Stamped(header=msg.header)
        result.vector.x = float(self.error_px(msg))
        self.output.publish(result)

    def error_px(self, msg):
        try:
            frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        except (ValueError, cv2.error):
            return math.nan
        error = lane_error(frame, self.cfg)
        return math.nan if error is None else error


def main(args=None):
    rclpy.init(args=args)
    node = LaneVision()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
