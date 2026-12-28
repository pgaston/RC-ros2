#!/usr/bin/env python3
"""Tests depth from the camera alone against the L2. Runs beside the usual launch and is
part of none: no other launch includes it, and nothing drives on what it publishes.

    ros2 launch rc_hardware_control sensors.launch.py                     # terminal 1
    ros2 launch rc_hardware_control camera_depth_test.launch.py \\
        model:=~/.ros/depth_models/first calibration:=~/.ros/depth_models/rig.json   # terminal 2

Drive, then Ctrl-C terminal 2 for the result. In Foxglove, fixed frame odom: /unilidar/cloud
and /camera_depth/points together, and /depth_vs_l2/image/compressed.

fixed_frame:=base_footprint compares without odometry, for a parked car only.
compare:=false runs the depth alone.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    def argument(name, kind=str):
        return ParameterValue(LaunchConfiguration(name), value_type=kind)

    return LaunchDescription([
        DeclareLaunchArgument('model', description='folder made by "analysis/lab export"'),
        DeclareLaunchArgument('calibration', default_value='',
                              description='json from "lab calib-import"; empty: the URDF\'s tape measurement'),
        DeclareLaunchArgument('runtime', default_value='tensorrt',
                              description='onnxruntime for a PC without TensorRT (slow)'),
        DeclareLaunchArgument('rate_hz', default_value='10.0', description='at most this many pictures a second'),
        DeclareLaunchArgument('image_topic', default_value='/camera/color/image_raw'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/color/camera_info'),
        DeclareLaunchArgument('fixed_frame', default_value='odom'),
        DeclareLaunchArgument('compare', default_value='true'),
        DeclareLaunchArgument('name', default_value='test', description='goes into the result folder\'s name'),
        Node(
            package='rc_hardware_control',
            executable='camera_depth.py',
            name='camera_depth',
            output='screen',
            parameters=[{
                'model': argument('model'),
                'calibration': argument('calibration'),
                'runtime': argument('runtime'),
                'rate_hz': argument('rate_hz', float),
                'image_topic': argument('image_topic'),
                'camera_info_topic': argument('camera_info_topic'),
            }],
        ),
        Node(
            condition=IfCondition(LaunchConfiguration('compare')),
            package='rc_hardware_control',
            executable='depth_vs_l2.py',
            name='depth_vs_l2',
            output='screen',
            parameters=[{'fixed_frame': argument('fixed_frame'), 'name': argument('name')}],
        ),
    ])
