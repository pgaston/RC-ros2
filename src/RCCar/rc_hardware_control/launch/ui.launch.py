#!/usr/bin/env python3
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """The iPad UI (Vizanti, issue #33). Included by the full launch (ui:=false
    leaves it out), which owns the filtered rosbridge on 9090 that the browser
    talks to. Don't also run it by hand: both would want port 5000.

    Vizanti's own launch file is not included: it starts a second rosbridge
    with no filters, a second rosapi, and a service handler that can start and
    kill processes.
    """
    return LaunchDescription([
        # The web page: http://<car>:5000
        Node(
            package='vizanti_server',
            executable='server.py',
            name='vizanti_flask_node',
            output='screen',
            parameters=[{
                'host': '0.0.0.0',
                'port': 5000,
                'port_rosbridge': 9090,
                'compression': 'cbor',
                # Served to a browser with no saved settings of its own.
                'default_widget_config': PathJoinSubstitution([
                    FindPackageShare('rc_hardware_control'), 'config', LaunchConfiguration('layout')]),
            }],
        ),
        # Merges /tf into the one topic the page reads, at 30 Hz at most.
        Node(
            package='vizanti_cpp',
            executable='tf_consolidator',
            name='vizanti_tf_handler_node',
            output='screen',
        ),
    ])
