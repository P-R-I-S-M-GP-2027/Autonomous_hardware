"""Keep capture, JPEG subscription and lane processing on the laptop."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def generate_launch_description():
    share = Path(get_package_share_directory('autonomous_bringup'))
    with (share / 'config' / 'config.yaml').open() as stream:
        params = yaml.safe_load(stream)['lane_follower_node']['ros__parameters']
    return LaunchDescription([
        DeclareLaunchArgument('start_camera', default_value='true', choices=['true', 'false']),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'physical_camera.launch.py')),
            condition=IfCondition(LaunchConfiguration('start_camera')),
        ),
        Node(package='autonomous_nav', executable='lane_vision', output='screen',
             parameters=[params]),
    ])
