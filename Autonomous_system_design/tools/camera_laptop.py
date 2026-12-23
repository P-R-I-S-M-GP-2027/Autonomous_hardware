"""View a Pi camera over SSH. Run from a laptop terminal with a display."""

import argparse
from pathlib import Path
import shlex
import struct
import subprocess
import sys
import time

import cv2
import numpy as np


def send(data):
    sys.stdout.buffer.write(struct.pack('!I', len(data)))
    sys.stdout.buffer.write(data)
    sys.stdout.buffer.flush()


def remote(mode, domain):
    import os
    import signal
    os.environ['ROS_DOMAIN_ID'] = str(domain)
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage

    def stop(signum, frame):
        raise SystemExit(0)

    signal.signal(signal.SIGTERM, stop)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('camera_ssh_preview')
    topic = '/camera/image_debug/compressed' if mode == 'debug' else '/camera/image_raw/compressed'
    camera = None
    try:
        if mode == 'capture':
            # Use a separate capture path only when the robot camera launch is off.
            camera = cv2.VideoCapture('/dev/video0', cv2.CAP_V4L2)
            if not camera.isOpened():
                sys.exit('Cannot open /dev/video0. Check USB and sudo fuser -v /dev/video0.')
            camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            camera.set(cv2.CAP_PROP_FRAME_WIDTH, 320)
            camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 240)
            camera.set(cv2.CAP_PROP_FPS, 15)
            publisher = node.create_publisher(CompressedImage, topic, 1)
            while rclpy.ok():
                ok, frame = camera.read()
                if not ok:
                    sys.exit('Capture failed. Check USB power and stop other camera launches.')
                msg = CompressedImage()
                msg.header.frame_id = 'camera_Link'
                msg.header.stamp = node.get_clock().now().to_msg()
                ok, jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 85])
                if not ok:
                    sys.exit('JPEG encoding failed.')
                msg.format = 'bgr8; jpeg compressed bgr8'
                msg.data = jpeg.tobytes()
                publisher.publish(msg)
                send(msg.data)
        else:
            last = time.monotonic()

            def forward(msg):
                nonlocal last
                send(msg.data)
                last = time.monotonic()

            node.create_subscription(CompressedImage, topic, forward, qos_profile_sensor_data)
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=1)
                if time.monotonic() - last > 10:
                    sys.exit(f'No frames on {topic} in ROS domain {domain}. Check the Pi launch.')
    finally:
        if camera is not None:
            camera.release()
        node.destroy_node()
        rclpy.try_shutdown()


def receive(stream):
    header = stream.read(4)
    if not header:
        return None
    if len(header) != 4 or not 0 < (size := struct.unpack('!I', header)[0]) <= 16000000:
        sys.exit('Invalid SSH frame header.')
    data = stream.read(size)
    if len(data) != size:
        sys.exit('Incomplete SSH frame.')
    frame = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    if frame is None:
        sys.exit('Invalid compressed image.')
    return frame


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('host', help='SSH user@Pi-address')
    parser.add_argument('--mode', choices=['raw', 'debug', 'capture'], default='raw')
    parser.add_argument('--domain', type=int, default=0)
    args = parser.parse_args()
    # Send this script via stdin so no file installation on the Pi is required.
    command = shlex.join(['bash', '-c', 'source /opt/ros/jazzy/setup.bash && '
                         f'exec /usr/bin/python3 - --remote {args.mode} {args.domain}'])
    with Path(__file__).open('rb') as script, subprocess.Popen(
            ['ssh', '-T', '--', args.host, command], stdin=script, stdout=subprocess.PIPE) as ssh:
        try:
            while (frame := receive(ssh.stdout)) is not None:
                cv2.imshow('Pi camera - Q to quit', frame)
                if cv2.waitKey(1) & 255 in (27, ord('q')):
                    return
            sys.exit(ssh.wait())
        finally:
            ssh.terminate()
            cv2.destroyAllWindows()


if __name__ == '__main__':
    try:
        if sys.argv[1:2] == ['--remote']:
            remote(sys.argv[2], int(sys.argv[3]))
        else:
            main()
    except (KeyboardInterrupt, BrokenPipeError):
        pass
