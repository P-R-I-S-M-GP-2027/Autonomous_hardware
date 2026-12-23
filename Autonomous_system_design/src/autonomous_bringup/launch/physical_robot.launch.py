import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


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
    drive_file = hardware_share / 'config' / 'drive.yaml'
    mock = LaunchConfiguration('mock_hardware')
    sensors = [
        Node(package='autonomous_bringup', executable=name, output='screen',
             parameters=[str(bringup_share / 'config' / 'sensors.yaml'),
                         {'mock_hardware': ParameterValue(mock, value_type=bool)}])
        for name in ('mpu6050', 'vl53l0x', 'ultrasonic')
    ]
    ekf_config = bringup_share / 'config' / 'ekf.yaml'

    robot_description = ParameterValue(
        Command(['xacro ', str(model_file)]),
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

    drive = Node(
        package='autonomous_hardware',
        executable='drive_node',
        output='screen',
        parameters=[str(drive_file), {'mock_hardware': ParameterValue(mock, value_type=bool)}],
        remappings=[('/cmd_vel', LaunchConfiguration('cmd_vel_topic'))],
        on_exit=Shutdown(reason='Drive node exited'),
    )

    camera_launch = IncludeLaunchDescription(
        condition=IfCondition(LaunchConfiguration('debug_camera')),
        launch_description_source=PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('autonomous_bringup'),
                'launch',
                'physical_camera.launch.py',
            ])
        ),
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
            'debug_camera', default_value='false',
            description='Enable the compressed camera feed for debugging.',
        ),
        robot_state_publisher,
        drive,
        camera_launch,
        *sensors,
        ekf_filter,
        rviz,
    ])
