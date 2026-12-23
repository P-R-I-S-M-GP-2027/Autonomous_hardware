"""Launch the mock robot on localhost and verify command, feedback and braking."""

import os
import secrets
import signal
import subprocess
from tempfile import TemporaryDirectory
import time
from uuid import uuid4

from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from sensor_msgs.msg import Imu, JointState, Range
from tf2_msgs.msg import TFMessage


def check(node, topic, process):
    topics = {
        '/joint_states': JointState, '/odom': Odometry,
        '/odometry/filtered': Odometry, '/imu': Imu, '/tof/range': Range,
        '/tf': TFMessage, '/diff_controller/cmd_vel': TwistStamped,
    }
    for side in ('front', 'front_left', 'front_right'):
        topics['/ultrasound/' + side] = Range
    expected = {
        'controller_manager', 'robot_state_publisher', 'twist_to_stamped',
        'mpu6050', 'vl53l0x', 'ultrasonic', 'ekf_filter_node',
        'joint_state_broadcaster', 'diff_controller',
    }
    controllers = node.create_client(ListControllers, '/controller_manager/list_controllers')
    seen = set()
    stopped = False
    driving = True

    def receive(key, msg):
        nonlocal stopped
        if key == '/tf' and not any(
            t.header.frame_id == 'odom' and t.child_frame_id == 'base_footprint'
            for t in msg.transforms
        ):
            return
        if key == '/diff_controller/cmd_vel':
            if driving and msg.twist.linear.x == 0.0:
                return  # Wait for all three sonar streams before checking motion.
            if msg.header.frame_id != 'base_footprint' or msg.twist.linear.x != command.linear.x:
                raise RuntimeError('Incorrect stamped velocity')
        if key == '/joint_states':
            if not {'left_wheel_joint', 'right_wheel_joint'} <= set(msg.name):
                raise RuntimeError('Missing wheel joints')
        if isinstance(msg, Odometry):
            if msg.header.frame_id != 'odom' or msg.child_frame_id != 'base_footprint':
                raise RuntimeError(f'Incorrect frames on {key}')
            if not msg.pose.pose.position.x > 0.0:
                return
        if key == '/odom':
            if not driving and abs(msg.twist.twist.linear.x) < 1e-5:
                stopped = True
            if driving and msg.twist.twist.linear.x <= 0.0:
                return
        if isinstance(msg, Range) and msg.range != 1.0:
            raise RuntimeError(f'Unexpected mock range on {key}')
        seen.add(key)

    for key, msg_type in topics.items():
        node.create_subscription(msg_type, key, lambda msg, k=key: receive(k, msg), 10)
    pub = node.create_publisher(Twist, topic, 10)
    command = Twist()
    command.linear.x = 0.04
    timer = node.create_timer(0.05, lambda: pub.publish(command))
    deadline = time.monotonic() + 35
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError('Launch exited early')
        rclpy.spin_once(node, timeout_sec=0.1)
        if driving and seen == set(topics):
            timer.cancel()
            driving = False
        if stopped and expected <= set(node.get_node_names()):
            if not controllers.wait_for_service(timeout_sec=5):
                raise RuntimeError('Controller manager service unavailable')
            future = controllers.call_async(ListControllers.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=5)
            if not future.done():
                raise RuntimeError('Controller manager did not respond')
            active = {c.name for c in future.result().controller if c.state == 'active'}
            if not {'joint_state_broadcaster', 'diff_controller'} <= active:
                raise RuntimeError(f'Unexpected active controllers: {active}')
            print('PASS: nine nodes, active controllers, ten streams, motion and braking')
            return
    missing = expected - set(node.get_node_names())
    raise RuntimeError(f'Missing nodes {missing}, streams {set(topics) - seen}, stopped={stopped}')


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
