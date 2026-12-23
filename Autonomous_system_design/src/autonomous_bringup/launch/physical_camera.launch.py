from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import (
    LaunchConfiguration, PathJoinSubstitution, PythonExpression, TextSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    video_device = LaunchConfiguration('video_device')
    image_width = LaunchConfiguration('image_width')
    image_height = LaunchConfiguration('image_height')
    camera_frame_id = LaunchConfiguration('camera_frame_id')

    v4l2_camera_node = Node(
        package='v4l2_camera',
        executable='v4l2_camera_node',
        name='v4l2_camera',
        namespace='camera',
        output='screen',
        parameters=[
            {
                'video_device': video_device,
                # Only advertise JPEG images for remote debugging.
                'image_raw.enable_pub_plugins': TextSubstitution(
                    text='[image_transport/compressed]'),
                'pixel_format': 'YUYV',
                'image_size': PythonExpression(
                    ['[int(', image_width, '), int(', image_height, ')]']
                ),
                'camera_frame_id': camera_frame_id,
                'use_sim_time': False,
            }
        ],
    )

    def lane_debug(condition=None):
        return Node(
            package='autonomous_nav',
            executable='lane_debug',
            condition=condition,
            output='screen',
            parameters=[PathJoinSubstitution([
                FindPackageShare('autonomous_bringup'), 'config', 'lane_debug.yaml',
            ])],
        )

    # Configure the format before the frame interval, since format changes
    # can reset the interval. Release the device before the ROS driver opens it.
    def start_camera(event, context):
        if event.returncode:
            return [LogInfo(msg=[
                'Camera setup failed on ', video_device,
                '. Skipping capture and lane debug. Check device ownership with fuser -v ',
                video_device, ' and supported modes with v4l2-ctl --list-formats-ext.',
            ])]
        return [v4l2_camera_node, lane_debug()]

    configure_camera = ExecuteProcess(
        condition=UnlessCondition(LaunchConfiguration('mock_hardware')),
        cmd=[
            'v4l2-ctl', '--device', video_device,
            ['--set-fmt-video=width=', image_width, ',height=', image_height,
             ',pixelformat=YUYV'],
            ['--set-parm=', LaunchConfiguration('camera_fps')],
            '--get-fmt-video', '--get-parm',
        ],
        output='screen',
        on_exit=start_camera,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'video_device',
            default_value='/dev/video0',
            description='V4L2 video device path for the physical camera',
        ),
        DeclareLaunchArgument(
            'image_width',
            default_value='320',
            description='Capture image width in pixels',
        ),
        DeclareLaunchArgument(
            'image_height',
            default_value='240',
            description='Capture image height in pixels',
        ),
        DeclareLaunchArgument(
            'camera_frame_id',
            default_value='camera_Link',
            description='TF frame ID matching the physical camera mount link',
        ),
        DeclareLaunchArgument(
            'camera_fps',
            default_value='15',
            description='Requested webcam capture rate in frames per second',
        ),
        DeclareLaunchArgument('mock_hardware', default_value='false',
                              description='Use an external image publisher instead of V4L2.'),
        configure_camera,
        lane_debug(condition=IfCondition(LaunchConfiguration('mock_hardware'))),
    ])
