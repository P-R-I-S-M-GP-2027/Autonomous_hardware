"""Run the opt-in launch on localhost with synthetic JPEGs and simulated wheels."""

import os
from pathlib import Path
import secrets
import signal
import subprocess
from tempfile import TemporaryDirectory
import time
from uuid import uuid4

import cv2
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from sensor_msgs.msg import CompressedImage, Range


def check(node, process, topic):
    latest = {}
    for key, kind, field in [
        (topic, Twist, lambda msg: msg.linear.x),
        ('/diff_controller/cmd_vel', TwistStamped, lambda msg: msg.twist.linear.x),
        ('/odom', Odometry, lambda msg: msg.twist.twist.linear.x),
    ]:
        node.create_subscription(
            kind, key, lambda m, k=key, f=field: latest.update({k: (time.monotonic(), f(m))}), 1)
    image = np.full((240, 320, 3), 255, np.uint8)
    image[:, 22:40] = image[:, 280:298] = 0
    jpeg = CompressedImage(format='jpeg', data=cv2.imencode('.jpg', image)[1].tobytes())
    camera = node.create_publisher(CompressedImage, '/camera/image_raw/compressed', 1)
    tof = node.create_publisher(Range, '/tof/range', 1)

    def phase(label, seconds, moving, images=True, distance=None):
        start = time.monotonic()
        next_pub = start
        while time.monotonic() - start < seconds:
            if process.poll() is not None:
                raise RuntimeError('Mock launch exited')
            if time.monotonic() >= next_pub:
                next_pub += 0.07
                if images:
                    jpeg.header.stamp = node.get_clock().now().to_msg()
                    camera.publish(jpeg)
                if distance is not None:
                    msg = Range(min_range=0.03, max_range=2.0, range=distance)
                    msg.header.stamp = node.get_clock().now().to_msg()
                    tof.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.01)
            if len(latest) != 3:
                continue
            if all(stamp > start and (value > 0.07 if moving else abs(value) < 0.001)
                   for stamp, value in latest.values()):
                if moving or time.monotonic() - start >= seconds - 0.2:
                    print('PASS', label, {k: round(v, 3) for k, (_, v) in latest.items()})
                    return
        raise RuntimeError(f'{label}: {latest}')

    phase('lane following', 35, True)
    phase('camera loss', 1.5, False, images=False)
    phase('camera recovery', 6, True)
    # Only stop the simulated ToF process belonging to this launch session.
    children = Path(f'/proc/{process.pid}/task/{process.pid}/children')
    for pid in children.read_text().split():
        args = Path(f'/proc/{pid}/cmdline').read_bytes().split(b'\0')
        if (any(arg.endswith(b'/vl53l0x') for arg in args)
                and os.getsid(int(pid)) == process.pid):
            os.kill(int(pid), signal.SIGINT)
            break
    else:
        raise RuntimeError('Mock ToF process missing')
    phase('range loss', 1.5, False)
    phase('range recovery', 6, True, distance=1.0)
    phase('obstacle', 1.5, False, distance=0.10)


def main():
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['ROS_DOMAIN_ID'] = str(10 + secrets.randbelow(90))
    os.environ.pop('ROS_STATIC_PEERS', None)
    os.environ.pop('ROS_LOCALHOST_ONLY', None)
    topic = '/test_' + uuid4().hex
    rclpy.init()
    node = rclpy.create_node('check_lane_pipeline')
    laptop = subprocess.Popen([
        'ros2', 'launch', 'autonomous_bringup', 'laptop_camera.launch.py',
        'start_camera:=false',
    ], start_new_session=True)
    process = subprocess.Popen([
        'ros2', 'launch', 'autonomous_bringup', 'physical_robot.launch.py',
        'mock_hardware:=true', 'autonomous:=true', 'debug_camera:=false',
        'cmd_vel_topic:=' + topic,
    ], start_new_session=True)
    try:
        check(node, process, topic)
    finally:
        for child in (laptop, process):
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
        for child in (laptop, process):
            try:
                child.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    with TemporaryDirectory() as home:
        os.environ['ROS_HOME'] = home
        main()
