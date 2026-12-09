#!/usr/bin/env python3
"""Records development bags for v3 (#54): the L2 cloud and IMU, and the
RealSense's colour images for the Colorized cloud (#52, milestone 2). Runs the
L2 bench launch (l2_test.launch.py: driver, mount TF, Foxglove), the camera in
colour only, and session_bag.py writing MCAP.

    ros2 launch rc_hardware_control l2_record.launch.py
    ros2 launch rc_hardware_control l2_record.launch.py camera:=false     # L2 only
    ros2 launch rc_hardware_control l2_record.launch.py raw_color:=true   # lossless colour
    ros2 launch rc_hardware_control l2_record.launch.py foxglove:=false
    ros2 launch rc_hardware_control l2_record.launch.py record:=false     # sensors, no bag

lidar:=false leaves out the L2 bench launch (driver, mount TF, Foxglove), for a
launch that runs the L2 itself (sensors.launch.py, through the watchdog).

Every l2_test.launch.py argument passes through (transport, mount_pitch, ...).
Bags go to ~/.ros/bags/l2/session_<date>-<time>, which is runs/bags/l2 in the
workspace on the host. Ctrl-C ends the recording.

Colour is recorded as JPEG (image_transport's compressed topic) by default:
640x480 at 15 fps raw is ~0.8 GB a minute, ~20x the compressed size.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

L2_TOPICS = ['/unilidar/cloud', '/unilidar/imu']
# /tf: the L2 driver's attitude and IMU -> lidar transforms; /tf_static: the mount.
TF_TOPICS = ['/tf', '/tf_static']
COLOR_IMAGE = '/camera/color/image_raw'
COLOR_INFO = '/camera/color/camera_info'


def is_true(value):
    return str(value).lower() in ('true', '1')


def bag_topics(camera, raw_color):
    """What the bag records. camera and raw_color are launch-argument strings or bools."""
    topics = L2_TOPICS + TF_TOPICS + ['/session_bag/status']
    if is_true(camera):
        topics += [COLOR_IMAGE if is_true(raw_color) else COLOR_IMAGE + '/compressed', COLOR_INFO]
    return topics


def camera_parameters(color_profile):
    """The RealSense in colour only: no depth, infrared, emitter or IMU.
    Names are those of the apt realsense2_camera 4.56.4 (see perception.launch.py)."""
    return {
        'camera_name': 'camera',
        # Host time, as the L2 driver uses (use_system_timestamp), so colour
        # frames and L2 points can be matched for colourising.
        'rgb_camera.global_time_enabled': True,
        'rgb_camera.color_profile': color_profile,
        'enable_color': True,
        'enable_depth': False,
        'enable_infra1': False,
        'enable_infra2': False,
        'enable_gyro': False,
        'enable_accel': False,
        'depth_module.emitter_enabled': 0,
        # The camera -> L2 extrinsic is calibrated in milestone 2, not taken from the driver.
        'publish_tf': False,
        'color_qos': 'SENSOR_DATA',
    }


def recorder_actions(context):
    if not is_true(LaunchConfiguration('record').perform(context)):
        return []
    topics = bag_topics(LaunchConfiguration('camera').perform(context),
                        LaunchConfiguration('raw_color').perform(context))
    return [Node(
        package='rc_hardware_control',
        executable='session_bag.py',
        name='session_bag',
        output='screen',
        parameters=[{
            'topics': topics,
            'output_dir': LaunchConfiguration('output_dir').perform(context),
            'storage_config': PathJoinSubstitution([
                FindPackageShare('rc_hardware_control'), 'config', 'session_bag_mcap.yaml'
            ]),
        }],
    )]


def generate_launch_description():
    args = [
        DeclareLaunchArgument('camera', default_value='true',
                              description='false to record the L2 alone'),
        DeclareLaunchArgument('color_profile', default_value='640x480x15',
                              description='RealSense colour stream WxHxFPS'),
        DeclareLaunchArgument('raw_color', default_value='false',
                              description='true records raw colour (~0.8 GB/min) instead of JPEG'),
        DeclareLaunchArgument('output_dir', default_value='~/.ros/bags/l2'),
        DeclareLaunchArgument('lidar', default_value='true',
                              description='false: the L2 runs elsewhere; camera and recorder only'),
        DeclareLaunchArgument('record', default_value='true',
                              description='false runs the L2 and camera without writing a bag'),
    ]

    # Launch configurations pass down to an include, so l2_test.launch.py's
    # own arguments can be given on this launch's command line.
    l2 = IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
        FindPackageShare('rc_hardware_control'), 'launch', 'l2_test.launch.py'])),
        condition=IfCondition(LaunchConfiguration('lidar')))

    camera = Node(
        condition=IfCondition(LaunchConfiguration('camera')),
        package='realsense2_camera',
        executable='realsense2_camera_node',
        name='camera',
        namespace='',
        output='screen',
        parameters=[camera_parameters(LaunchConfiguration('color_profile'))],
    )

    return LaunchDescription(args + [l2, camera, OpaqueFunction(function=recorder_actions)])
