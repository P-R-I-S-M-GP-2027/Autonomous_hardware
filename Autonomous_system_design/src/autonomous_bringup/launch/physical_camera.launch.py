import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import (
    EqualsSubstitution, LaunchConfiguration, PythonExpression, TextSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Built by tools/build_libcamera.sh. The ROS package of libcamera 0.8.0 fails its
# own signature check on the Raspberry Pi and crashes when the camera starts.
LIBCAMERA = Path.home() / 'libcamera' / 'lib'


def camera_environment():
    if not (LIBCAMERA / 'libcamera.so').exists():
        return {}
    paths = [str(LIBCAMERA), os.environ.get('LD_LIBRARY_PATH', '')]
    return {'LD_LIBRARY_PATH': os.pathsep.join(filter(None, paths))}


def generate_launch_description():
    video_device = LaunchConfiguration('video_device')
    image_width = LaunchConfiguration('image_width')
    image_height = LaunchConfiguration('image_height')
    camera_frame_id = LaunchConfiguration('camera_frame_id')

    # Ribbon camera. The driver publishes image_raw/compressed itself.
    csi_camera_node = Node(
        condition=IfCondition(EqualsSubstitution(LaunchConfiguration('camera_type'), 'csi')),
        package='camera_ros',
        executable='camera_node',
        name='camera',
        additional_env=camera_environment(),
        output='screen',
        parameters=[
            {
                'width': ParameterValue(image_width, value_type=int),
                'height': ParameterValue(image_height, value_type=int),
                'format': 'RGB888',
                'frame_id': camera_frame_id,
                # Shortest and longest frame time in microseconds.
                'FrameDurationLimits': PythonExpression(
                    ['[round(1e6 / ', LaunchConfiguration('camera_fps'), ')] * 2']
                ),
                'use_sim_time': False,
            }
        ],
    )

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

    # Configure the format before the frame interval, since format changes
    # can reset the interval. Release the device before the ROS driver opens it.
    def start_camera(event, context):
        if event.returncode:
            return [
                LogInfo(msg='Camera setup failed. Capture rate may differ from requested FPS.'),
                v4l2_camera_node,
            ]
        return [v4l2_camera_node]

    configure_camera = ExecuteProcess(
        condition=IfCondition(EqualsSubstitution(LaunchConfiguration('camera_type'), 'usb')),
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
            'camera_type',
            default_value='csi',
            choices=['csi', 'usb'],
            description='csi for a ribbon camera, usb for a webcam',
        ),
        DeclareLaunchArgument(
            'video_device',
            default_value='/dev/video0',
            description='V4L2 video device path, used by the USB camera only',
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
            description='Requested capture rate in frames per second',
        ),
        csi_camera_node,
        configure_camera,
    ])
