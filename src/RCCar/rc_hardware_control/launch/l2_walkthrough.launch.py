#!/usr/bin/env python3
"""Recording preset for a 3D walkthrough (milestone 2, Colorized cloud): the
L2 recorder (l2_record.launch.py) with the v3 mount and settings suited to a
slow drive on the stock radio. Nothing here drives the car.

    ros2 launch rc_hardware_control l2_walkthrough.launch.py
    ros2 launch rc_hardware_control l2_walkthrough.launch.py calibration:=true

A drive: launch, wait for "recording" on /session_bag/status (record_delay lets
the L2 spin up first), keep the car still ~10 s so odometry can settle the IMU,
then drive slowly (under ~0.5 m/s, gentle turns) and end where you started, so
loop closure has a loop. Ctrl-C ends the bag.

calibration:=true is for the camera -> L2 extrinsic: the car parked still in
front of a feature-rich scene for ~30 s, with raw (lossless) colour at the same
colour_profile as the drives, since the extrinsic and intrinsics hold for that
resolution only. Recalibrate whenever the camera moves on its ball head.

Every l2_record.launch.py and l2_test.launch.py argument passes through.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

# The v3 mount (2020 mast, horizontal bar 10-20 deg down): the L2 upside down,
# so rolled half a turn, and tilted down. Measure x and z on the car (metres,
# base_link to the L2) and pass them; pitch defaults to the middle of the range.
MOUNT = {
    'mount_roll': '3.14159',
    'mount_pitch': '0.26',   # ~15 deg; positive tilts the L2 down
    'mount_x': '0.0',
    'mount_z': '0.0',
}


def recorder(context):
    calibration = LaunchConfiguration('calibration').perform(context).lower() in ('true', '1')
    arguments = {name: LaunchConfiguration(name) for name in
                 ('color_profile', 'record_delay', *MOUNT)}
    arguments['raw_color'] = 'true' if calibration else LaunchConfiguration('raw_color')
    arguments['output_dir'] = ('~/.ros/bags/l2/calibration' if calibration
                               else LaunchConfiguration('output_dir'))
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('rc_hardware_control'), 'launch', 'l2_record.launch.py'])),
        launch_arguments=list(arguments.items()),
    )]


def generate_launch_description():
    args = [
        DeclareLaunchArgument('calibration', default_value='false',
                              description='true: a still bag with raw colour for the camera -> L2 extrinsic'),
        # 1280x720 gives the colouring (and any later photo-based reconstruction)
        # 3x the pixels of the recorder's 640x480, and roughly 3x its ~70 MB/min as JPEG.
        # Raw at this size is ~2.5 GB/min, fine for a 30 s calibration bag.
        DeclareLaunchArgument('color_profile', default_value='1280x720x15'),
        DeclareLaunchArgument('raw_color', default_value='false'),
        DeclareLaunchArgument('record_delay', default_value='12',
                              description='seconds for the L2 to spin up before the bag starts'),
        DeclareLaunchArgument('output_dir', default_value='~/.ros/bags/l2/walkthrough'),
    ] + [DeclareLaunchArgument(name, default_value=value) for name, value in MOUNT.items()]
    return LaunchDescription(args + [OpaqueFunction(function=recorder)])
