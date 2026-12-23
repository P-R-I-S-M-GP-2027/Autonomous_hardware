"""Exercise the standalone drive, sensor publishers, state publisher and EKF."""

import math
import os
import secrets
import signal
import subprocess
from tempfile import TemporaryDirectory
import time
from uuid import uuid4

import cv2
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CompressedImage, Imu, JointState, Range
from tf2_msgs.msg import TFMessage


def check(node, topic, process):
    expected = {'drive_node', 'robot_state_publisher', 'mpu6050', 'vl53l0x',
                'ultrasonic', 'ekf_filter_node', 'lane_debug'}
    frames = {'/imu': 'base_link', '/tof/range': 'TOF_Link',
              '/ultrasound/front_left': 'ult1_Link', '/ultrasound/front': 'ult2_Link',
              '/ultrasound/front_right': 'ult3_Link'}
    topics = {'/odom': Odometry, '/odometry/filtered': Odometry, '/joint_states': JointState,
              '/tf': TFMessage, '/tf_static': TFMessage, '/imu': Imu}
    topics.update({key: Range for key in frames if key != '/imu'})
    debug_topic = '/camera/image_debug/compressed'
    topics[debug_topic] = CompressedImage
    camera = node.create_publisher(CompressedImage, '/camera/image_raw/compressed', 1)
    image = np.full((240, 320, 3), 240, np.uint8)
    image[:, 72:89] = image[:, 232:249] = 0
    frame = CompressedImage(format='jpeg', data=cv2.imencode('.jpg', image)[1].tobytes())
    frame.header.frame_id = 'camera_Link'
    frame.header.stamp = node.get_clock().now().to_msg()
    camera_timer = node.create_timer(0.1, lambda: camera.publish(frame))
    transforms = {}
    latest = {}

    def receive(key, msg):
        if isinstance(msg, TFMessage):
            for transform in msg.transforms:
                transforms[transform.child_frame_id] = transform.header.frame_id
        if isinstance(msg, Odometry):
            if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_footprint':
                raise RuntimeError(f'Incorrect frames on {key}')
            if not all(map(math.isfinite, (msg.pose.pose.position.x, msg.twist.twist.linear.x,
                                           msg.twist.twist.angular.z))):
                raise RuntimeError(f'Invalid odometry on {key}')
        if key in frames and msg.header.frame_id != frames[key]:
            raise RuntimeError(f'Wrong frame on {key}')
        if isinstance(msg, Range) and msg.range != 1.0:
            raise RuntimeError(f'Unexpected mock range on {key}')
        if isinstance(msg, JointState) and msg.name != ['left_wheel_joint', 'right_wheel_joint']:
            raise RuntimeError('Incorrect wheel joints')
        latest[key] = msg

    static = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for key, msg_type in topics.items():
        qos = static if key == '/tf_static' else 10
        node.create_subscription(msg_type, key, lambda msg, k=key: receive(k, msg), qos)
    pub = node.create_publisher(Twist, topic, 1)
    command = Twist()
    timer = node.create_timer(0.05, lambda: pub.publish(command))

    def wait(label, condition, timeout=5):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if process.poll() is not None:
                raise RuntimeError('Launch exited early')
            rclpy.spin_once(node, timeout_sec=0.05)
            if condition():
                return
        raise RuntimeError(f'Timeout during {label}, missing topics {topics.keys() - latest.keys()}, '
                           f'nodes {expected - set(node.get_node_names())}, TF {transforms}')

    edges = {frame: 'base_link' for frame in [*frames.values(), 'left_wheel_Link',
                                               'right_wheel_Link']}
    edges.update(base_link='base_footprint', base_footprint='odom')
    wait('startup', lambda: latest.keys() == topics.keys()
         and expected <= set(node.get_node_names()) and edges.items() <= transforms.items()
         and pub.get_subscription_count() == 1, 30)
    camera_timer.cancel()
    debug = latest[debug_topic]
    if debug.header != frame.header or 'jpeg' not in debug.format:
        raise RuntimeError('Camera header or JPEG format mismatch')
    overlay = cv2.imdecode(np.frombuffer(debug.data, np.uint8), cv2.IMREAD_COLOR)
    if overlay is None or overlay.shape != image.shape or overlay[162, 160, 2] > 100 or (
            overlay[162, 160, 1] < 180):
        raise RuntimeError('Missing green lane midpoint in debug JPEG')
    if {'rviz2', 'v4l2_camera'} & set(node.get_node_names()):
        raise RuntimeError('Unexpected physical camera or RViz in mock launch')
    for key, name in [('/imu', 'ekf_filter_node'), ('/odom', 'ekf_filter_node'),
                      ('/joint_states', 'robot_state_publisher'), (topic, 'drive_node')]:
        wait(f'{name} subscription to {key}', lambda: any(
            info.node_name == name for info in node.get_subscriptions_info_by_topic(key)))

    def velocity():
        return latest['/odom'].twist.twist

    # Exercise saturation and malformed input only on the isolated mock topic.
    command.linear.x = 1.0
    limit = 6 * 100 * 2 * math.pi * 0.03425 / 896
    wait('wheel speed limit', lambda: math.isclose(velocity().linear.x, limit, rel_tol=1e-6))
    command.linear.x = math.nan
    wait('invalid command stop', lambda: velocity().linear.x == 0)
    command.linear.x = 0.04
    wait('forward motion', lambda: 0 < velocity().linear.x < limit / 2
         and min(latest['/joint_states'].velocity) > 0
         and latest['/odometry/filtered'].pose.pose.position.x > 0.001)
    command.linear.x = 0.0
    command.angular.z = 0.6
    wait('left turn', lambda: velocity().angular.z > 0
         and latest['/joint_states'].velocity[0] < 0 < latest['/joint_states'].velocity[1])
    command.angular.z = 0.0
    command.linear.x = -0.04
    wait('reverse', lambda: velocity().linear.x < 0 and max(latest['/joint_states'].velocity) < 0)
    timer.cancel()
    wait('timeout braking', lambda: velocity().linear.x == velocity().angular.z == 0
         and all(v == 0 for v in latest['/joint_states'].velocity), 1.5)
    print('PASS: seven nodes, eleven streams, lane JPEG, TF, EKF, forward, turn, reverse and braking')


def main():
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['ROS_DOMAIN_ID'] = str(10 + secrets.randbelow(90))
    os.environ.pop('ROS_STATIC_PEERS', None)
    os.environ.pop('ROS_LOCALHOST_ONLY', None)
    topic = '/mock_cmd_' + uuid4().hex
    rclpy.init()
    node = rclpy.create_node('check_mock_stack')
    process = subprocess.Popen([
        'ros2', 'launch', 'autonomous_bringup', 'physical_robot.launch.py',
        'mock_hardware:=true', 'cmd_vel_topic:=' + topic,
    ], start_new_session=True)
    try:
        check(node, topic, process)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=25)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
            raise


if __name__ == '__main__':
    with TemporaryDirectory(prefix="mock_ros_") as home:
        os.environ["ROS_HOME"] = home
        main()
