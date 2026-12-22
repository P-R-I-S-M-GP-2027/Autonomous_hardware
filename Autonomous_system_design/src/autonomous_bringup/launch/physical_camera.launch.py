from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    video_device = LaunchConfiguration('video_device')
    image_width = LaunchConfiguration('image_width')
    image_height = LaunchConfiguration('image_height')
    camera_frame_id = LaunchConfiguration('camera_frame_id')

    v4l2_camera_node = Node(
        package='v4l2_camera',
        executable='v4l2_camera_node',
        name='v4l2_camera',
        output='screen',
        parameters=[
            {
                'video_device': video_device,
                'pixel_format': 'YUYV',
                'image_size': PythonExpression(
                    ['[int(', image_width, '), int(', image_height, ')]']
                ),
                'camera_frame_id': camera_frame_id,
                'use_sim_time': False,
            }
        ],
        remappings=[
            ('image_raw', '/camera/image_raw'),
            ('camera_info', '/camera/camera_info'),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'video_device',
            default_value='/dev/video0',
            description='V4L2 video device path for the physical camera',
        ),
        DeclareLaunchArgument(
            'image_width',
            default_value='640',
            description='Capture image width in pixels',
        ),
        DeclareLaunchArgument(
            'image_height',
            default_value='480',
            description='Capture image height in pixels',
        ),
        DeclareLaunchArgument(
            'camera_frame_id',
            default_value='camera_Link',
            description='TF frame ID matching the physical camera mount link',
        ),
        v4l2_camera_node,
    ])
