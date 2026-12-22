import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler,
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
    motion_config = bringup_share / 'config' / 'config.yaml'
    ekf_config = bringup_share / 'config' / 'ekf.yaml'

    video_device = LaunchConfiguration('video_device')
    image_width = LaunchConfiguration('image_width')
    image_height = LaunchConfiguration('image_height')
    camera_frame_id = LaunchConfiguration('camera_frame_id')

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

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[
            {'robot_description': robot_description},
            str(controllers_file),
        ],
        output='screen',
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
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

    start_diff_drive_after_joint_states = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[diff_drive_spawner],
        )
    )

    list_after_diff_drive = RegisterEventHandler(
        OnProcessExit(
            target_action=diff_drive_spawner,
            on_exit=[ExecuteProcess(
                cmd=['ros2', 'control', 'list_controllers', '-c', '/controller_manager'],
                output='screen',
            )],
        )
    )

    camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('autonomous_bringup'),
                'launch',
                'physical_camera.launch.py',
            ])
        ),
        launch_arguments={
            'video_device': video_device,
            'image_width': image_width,
            'image_height': image_height,
            'camera_frame_id': camera_frame_id,
        }.items(),
    )

    twist_to_stamped = Node(
        package='autonomous_nav',
        executable='twist_to_stamped',
        name='twist_to_stamped',
        output='screen',
        parameters=[{
            'input_topic': '/cmd_vel',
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
    has_display = bool(os.getenv('DISPLAY') or os.getenv('WAYLAND_DISPLAY'))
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
        DeclareLaunchArgument(
            'use_rviz', default_value=str(has_display).lower(),
            description='Start RViz when a display is available by default.',
        ),
        DeclareLaunchArgument('video_device', default_value='/dev/video4'),
        DeclareLaunchArgument('image_width', default_value='640'),
        DeclareLaunchArgument('image_height', default_value='480'),
        DeclareLaunchArgument('camera_frame_id', default_value='camera_Link'),
        robot_state_publisher,
        control_node,
        list_after_diff_drive,
        start_diff_drive_after_joint_states,
        joint_state_broadcaster_spawner,
        camera_launch,
        ekf_filter,
        twist_to_stamped,
        rviz,
    ])
