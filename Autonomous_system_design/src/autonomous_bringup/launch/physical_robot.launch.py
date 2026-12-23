import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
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
            'debug_camera', default_value=LaunchConfiguration('autonomous'),
            description='Enable the compressed camera feed for debugging.',
        ),
        robot_state_publisher,
        control_node,
        check_diff_drive,
        start_diff_drive_after_joint_states,
        joint_state_broadcaster_spawner,
        camera_launch,
        lane_driver,
        *sensors,
        ekf_filter,
        twist_to_stamped,
        rviz,
    ])
