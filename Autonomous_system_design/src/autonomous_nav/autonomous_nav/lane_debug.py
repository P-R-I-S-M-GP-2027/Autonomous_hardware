"""Publish a headless JPEG lane overlay without sending any drive commands."""

from dataclasses import dataclass

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage


@dataclass
class Settings:
    roi_top_ratio: float = 0.55
    roi_bottom_ratio: float = 0.80
    black_gray_thresh: int = 75
    tape_max_sat: int = 80
    min_tape_width_px: int = 12
    max_tape_width_px: int = 110
    min_lane_width_px: int = 220
    max_lane_width_px: int = 540
    center_tolerance_px: int = 15
    jpeg_quality: int = 80


def annotate(image, cfg):
    """Draw the camera axis and a midpoint only for a plausible pair of tape strips."""
    h, w = image.shape[:2]
    top, bottom = int(h * cfg.roi_top_ratio), int(h * cfg.roi_bottom_ratio)
    scale = w / 640
    roi = image[top:bottom]
    gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
    sat = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)[:, :, 1]
    mask = cv2.inRange(gray, 0, cfg.black_gray_thresh) & cv2.inRange(sat, 0, cfg.tape_max_sat)
    mask = cv2.medianBlur(mask, 2 * round(3 * scale) + 1)
    kernel = np.ones((round(h * 0.035) | 1, round(5 * scale) | 1), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    axis, row = w // 2, (bottom - top) // 2
    candidates = []
    for contour in contours:
        x, y, width, height = cv2.boundingRect(contour)
        if height < 0.45 * len(mask) or not y <= row < y + height:
            continue
        # Measure at one image row so slanted strips do not bias the midpoint.
        pixels = np.flatnonzero(mask[row, x:x + width])
        if not cfg.min_tape_width_px * scale <= len(pixels) <= cfg.max_tape_width_px * scale:
            continue
        candidates.append(x + int(np.median(pixels)))
        cv2.drawContours(roi, [contour], -1, (0, 220, 255), 2)

    cv2.rectangle(image, (0, top), (w - 1, bottom), (255, 255, 0), 1)
    cv2.line(image, (axis, top - 10), (axis, bottom + 10), (255, 100, 0), 2)
    status, color = 'NO LANE', (0, 60, 255)
    offset = None
    if len(candidates) == 1:
        status = 'ONE EDGE'
    elif len(candidates) >= 2:
        status = 'AMBIGUOUS LANE'
        if len(candidates) == 2:
            left, right = sorted(candidates)
            gap = (right - left) / scale
            if cfg.min_lane_width_px <= gap <= cfg.max_lane_width_px:
                center = (left + right) // 2
                offset = center - axis
                color = (0, 255, 0)
                status = 'CENTERED' if abs(offset) <= cfg.center_tolerance_px * scale else (
                    'LANE LEFT' if offset < 0 else 'LANE RIGHT')
                status += f'  {offset:+d} px'
                cv2.line(image, (left, top + row), (right, top + row), color, 2)
                cv2.circle(image, (center, top + row), max(4, round(8 * scale)), color, -1)
    cv2.rectangle(image, (0, 0), (w, 30), (20, 20, 20), -1)
    cv2.putText(image, status, (8, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 1, cv2.LINE_AA)
    return offset


class LaneDebug(Node):

    def __init__(self):
        super().__init__('lane_debug')
        values = {k: self.declare_parameter(k, v).value for k, v in vars(Settings()).items()}
        self.cfg = Settings(**values)
        if not 0 <= self.cfg.roi_top_ratio < self.cfg.roi_bottom_ratio <= 1:
            raise ValueError('Invalid lane region ratios')
        self.output = self.create_publisher(CompressedImage, '/camera/image_debug/compressed', 1)
        self.create_subscription(CompressedImage, '/camera/image_raw/compressed',
                                 self.receive, qos_profile_sensor_data)
        self.watchdog = self.create_timer(5.0, self.warn_missing)

    def warn_missing(self):
        self.get_logger().warning('No usable frames on /camera/image_raw/compressed for 5 s')

    def receive(self, msg):
        try:
            image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                raise ValueError('Invalid compressed frame')
            annotate(image, self.cfg)
            ok, data = cv2.imencode('.jpg', image,
                                    [cv2.IMWRITE_JPEG_QUALITY, self.cfg.jpeg_quality])
            if not ok:
                raise ValueError('JPEG encoding failed')
        except (cv2.error, ValueError) as error:
            self.get_logger().warning(str(error), throttle_duration_sec=5.0)
            return
        self.output.publish(CompressedImage(
            header=msg.header, format='bgr8; jpeg compressed bgr8', data=data.tobytes()))
        self.watchdog.reset()


def main(args=None):
    rclpy.init(args=args)
    node = LaneDebug()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
