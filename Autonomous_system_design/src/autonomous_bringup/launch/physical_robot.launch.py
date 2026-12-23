import os
from pathlib import Path
import re
import shlex

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def start_laptop(context):
    host = LaunchConfiguration('laptop_host').perform(context)
    if not host:
        return []
    if not re.fullmatch(r'(?:[a-zA-Z0-9_][a-zA-Z0-9_.-]*@)?[a-zA-Z0-9][a-zA-Z0-9.-]*', host):
        raise ValueError('Use a laptop SSH alias or user@hostname')
    domain = int(os.environ.get('ROS_DOMAIN_ID', '0'))
    command = (
        'set -e; cd "$HOME/Autonomous_hardware/Autonomous_system_design"; '
        'source install/setup.bash; '
        f'export ROS_DOMAIN_ID={domain}; '
        'exec ros2 launch autonomous_bringup laptop_camera.launch.py'
    )
    return [ExecuteProcess(
        cmd=['ssh', '-tt', '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes',
             '-o', 'ConnectTimeout=5', '-o', 'ServerAliveInterval=5',
             host, 'bash -c ' + shlex.quote(command)],
        output='screen',
        on_exit=Shutdown(reason='Laptop camera session ended'),
    )]


def generate_launch_description():
    description_share = Path(
        get_package_share_directory('autonomous_description')
    )
    bringup_share = Path(
        get_package_share_directory('autonomous_bringup')
    )
    hardware_share = Path(
        get_package_share_directory('autonomous_hardware')
    )

    model_file = description_share / 'urdf' / 'shellcar_physical.urdf.xacro'
    rviz_file = description_share / 'rviz' / 'urdf.rviz'
    controllers_file = hardware_share / 'config' / 'controller.yaml'
    mock = LaunchConfiguration('mock_hardware')
    sensors = [
        Node(package='autonomous_bringup', executable=name, output='screen',
             parameters=[str(bringup_share / 'config' / 'sensors.yaml'),
                         {'mock_hardware': ParameterValue(mock, value_type=bool)}])
        for name in ('mpu6050', 'vl53l0x', 'ultrasonic')
    ]
    ekf_config = bringup_share / 'config' / 'ekf.yaml'

    robot_description = ParameterValue(
        Command(['xacro ', str(model_file), ' mock_hardware:=', mock]),
        value_type=str,
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': False,
        }],
        output='screen',
    )

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        on_exit=Shutdown(reason='Controller manager exited'),
        parameters=[
            {'robot_description': robot_description},
            str(controllers_file),
        ],
        output='screen',
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager',
                   '/controller_manager', '--controller-manager-timeout', '30'],
        output='screen',
    )

    diff_drive_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'diff_controller', '--controller-manager', '/controller_manager',
            '--controller-ros-args=--ros-args -r /diff_controller/odom:=/odom',
        ],
        output='screen',
    )

    def after_success(process, label, next_action=None):
        def handle_exit(event, context):
            if context.is_shutdown:
                return []
            if event.returncode:
                return [Shutdown(reason=f'{label} failed with code {event.returncode}')]
            return [next_action] if next_action else []

        return RegisterEventHandler(
            OnProcessExit(target_action=process, on_exit=handle_exit)
        )

    start_diff_drive_after_joint_states = after_success(
        joint_state_broadcaster_spawner, 'Joint state broadcaster', diff_drive_spawner)
    check_diff_drive = after_success(diff_drive_spawner, 'Differential drive controller')

    lane_driver = Node(
        condition=IfCondition(LaunchConfiguration('autonomous')),
        package='autonomous_nav',
        executable='lane_driver',
        name='lane_follower_node',
        output='screen',
        parameters=[str(bringup_share / 'config' / 'config.yaml'), {
            'cmd_vel_topic': LaunchConfiguration('cmd_vel_topic'),
        }],
    )

    twist_to_stamped = Node(
        package='autonomous_nav',
        executable='twist_to_stamped',
        name='twist_to_stamped',
        output='screen',
        parameters=[str(bringup_share / 'config' / 'sensors.yaml'), {
            'input_topic': LaunchConfiguration('cmd_vel_topic'),
            'use_tof': ParameterValue(LaunchConfiguration('autonomous'), value_type=bool),
            'output_topic': '/diff_controller/cmd_vel',
            'frame_id': 'base_footprint',
        }],
    )

    ekf_filter = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[str(ekf_config), {'use_sim_time': False}],
        output='screen',
    )

    # Keep the display and authorization cookie supplied by the SSH session.
    rviz_env = {}
    if os.getenv('SSH_CONNECTION') and os.getenv('DISPLAY'):
        rviz_env = {'QT_QPA_PLATFORM': 'xcb', 'QT_X11_NO_MITSHM': '1'}

    rviz = Node(
        condition=IfCondition(LaunchConfiguration('use_rviz')),
        additional_env=rviz_env,
        package='rviz2',
        executable='rviz2',
        arguments=['-d', str(rviz_file)],
        parameters=[{'use_sim_time': False}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel'),
        DeclareLaunchArgument(
            'mock_hardware', default_value='false', choices=['true', 'false'],
            description='Use simulated wheels and fixed sensor readings without GPIO.',
        ),
        DeclareLaunchArgument(
            'use_rviz', default_value='false',
            description='Start RViz on the robot when explicitly enabled.',
        ),
        DeclareLaunchArgument(
            'autonomous', default_value='false', choices=['true', 'false'],
            description='Enable autonomous lane driving with fresh sensor inputs.',
        ),
        DeclareLaunchArgument(
            'laptop_host', default_value='',
            description='SSH destination. Omit when laptop_camera is running.',
        ),
        DeclareLaunchArgument(
            'debug_camera', default_value=LaunchConfiguration('autonomous'),
            description='Start laptop capture via SSH if laptop_host is provided.',
        ),
        robot_state_publisher,
        control_node,
        check_diff_drive,
        start_diff_drive_after_joint_states,
        joint_state_broadcaster_spawner,
        OpaqueFunction(function=start_laptop,
                       condition=IfCondition(LaunchConfiguration('debug_camera'))),
        lane_driver,
        *sensors,
        ekf_filter,
        twist_to_stamped,
        rviz,
    ])
