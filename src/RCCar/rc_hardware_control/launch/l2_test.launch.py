#!/usr/bin/env python3
"""Bench test for the Unitree L2 lidar, the v3 main sensor. Runs only the L2
driver, a static TF placing it on the car, and (by default) Foxglove, so it can
run on the current car without touching the full launch.

    ros2 launch rc_hardware_control l2_test.launch.py
    ros2 launch rc_hardware_control l2_test.launch.py transport:=serial
    ros2 launch rc_hardware_control l2_test.launch.py mount_pitch:=0.5   # tilted down

In Foxglove (ws://<car>:8765) set the fixed frame to unilidar_imu_initial and
add /unilidar/cloud. The driver publishes unilidar_imu_initial -> unilidar_imu
(the L2's own IMU attitude) and unilidar_imu -> unilidar_lidar; this launch adds
<parent_frame> -> unilidar_imu_initial for where the L2 sits.

car_tree:=true is for the car (sensors.launch.py sets it): the driver's /tf goes
to /unilidar/tf instead, so its attitude TF stays off the car's tree (v3 spec,
Frames), and this launch publishes no mount: the URDF fixes the L2 to base_link
from Vehicle geometry (#57), and the mount_* arguments do not apply.

Needs the driver built first: scripts/fetch_unilidar.sh, then
colcon build --packages-up-to unitree_lidar_ros2 rc_hardware_control.
"""
from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE = 'unitree_lidar_ros2'

# initialize_type and work_mode per transport (unilidar_sdk2 README, 3.2).
# work_mode bit 3 picks serial; the other bits stay 0: 180 deg FOV, 3D, IMU on,
# spins at power-on. The L2 ships in Ethernet mode.
TRANSPORTS = {
    'ethernet': {'initialize_type': 2, 'work_mode': 0},
    'serial': {'initialize_type': 1, 'work_mode': 8},
}


def is_true(value):
    return str(value).lower() in ('true', '1')


def lidar_actions(context):
    """The L2 driver, or a message if it is not built here. Looked up first: a
    missing package would otherwise end the launch with a traceback."""
    try:
        get_package_prefix(PACKAGE)
    except PackageNotFoundError:
        return [LogInfo(msg=f'No L2 driver: {PACKAGE} is not built (scripts/fetch_unilidar.sh).')]
    transport = LaunchConfiguration('transport').perform(context).lower()
    if transport not in TRANSPORTS:
        return [LogInfo(msg=f"transport must be one of {sorted(TRANSPORTS)}, not '{transport}'.")]
    car_tree = is_true(LaunchConfiguration('car_tree').perform(context))
    return [Node(
        package=PACKAGE,
        executable='unitree_lidar_ros2_node',
        name='unitree_lidar',
        output='screen',
        remappings=[('/tf', '/unilidar/tf')] if car_tree else [],
        parameters=[{
            **TRANSPORTS[transport],
            'use_system_timestamp': True,
            'range_min': 0.0,
            'range_max': float(LaunchConfiguration('range_max').perform(context)),
            'cloud_scan_num': 18,
            'serial_port': LaunchConfiguration('serial_port').perform(context),
            'baudrate': 4000000,
            # Factory addresses: the L2 is 192.168.1.62 and sends to 192.168.1.2,
            # so the Jetson's Ethernet port needs that address (README).
            'lidar_ip': LaunchConfiguration('lidar_ip').perform(context),
            'lidar_port': 6101,
            'local_ip': LaunchConfiguration('local_ip').perform(context),
            'local_port': 6201,
            'cloud_frame': 'unilidar_lidar',
            'cloud_topic': 'unilidar/cloud',
            'imu_frame': 'unilidar_imu',
            'imu_topic': 'unilidar/imu',
        }],
    )]


def mount_actions(context):
    """Where the L2 sits on the bench: parent_frame -> unilidar_imu_initial, with
    the driver's attitude TF below it. On the car (car_tree), nothing: the URDF
    has the mount."""
    if is_true(LaunchConfiguration('car_tree').perform(context)):
        return []
    return [Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='l2_mount_tf',
        arguments=[
            '--x', LaunchConfiguration('mount_x'),
            '--y', LaunchConfiguration('mount_y'),
            '--z', LaunchConfiguration('mount_z'),
            '--roll', LaunchConfiguration('mount_roll'),
            '--pitch', LaunchConfiguration('mount_pitch'),
            '--yaw', LaunchConfiguration('mount_yaw'),
            '--frame-id', LaunchConfiguration('parent_frame'),
            '--child-frame-id', 'unilidar_imu_initial',
        ],
    )]


def generate_launch_description():
    args = [
        DeclareLaunchArgument('transport', default_value='ethernet',
                              description='ethernet or serial (USB-C, /dev/ttyACM0)'),
        DeclareLaunchArgument('lidar_ip', default_value='192.168.1.62'),
        DeclareLaunchArgument('local_ip', default_value='192.168.1.2',
                              description="The Jetson's address on the L2 link"),
        DeclareLaunchArgument('serial_port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('range_max', default_value='30.0',
                              description='metres; the L2 reaches 30 m at 90% reflectivity'),
        DeclareLaunchArgument('parent_frame', default_value='base_link'),
        DeclareLaunchArgument('mount_x', default_value='0.0'),
        DeclareLaunchArgument('mount_y', default_value='0.0'),
        DeclareLaunchArgument('mount_z', default_value='0.0'),
        DeclareLaunchArgument('mount_roll', default_value='0.0'),
        DeclareLaunchArgument('mount_pitch', default_value='0.0',
                              description='radians, positive tilts the L2 down'),
        DeclareLaunchArgument('mount_yaw', default_value='0.0'),
        DeclareLaunchArgument('foxglove', default_value='true',
                              description="false if the full launch's bridge is already up"),
        DeclareLaunchArgument('car_tree', default_value='false',
                              description='true: on the car, the URDF has the mount; driver TF off /tf'),
    ]

    # Same settings as the full launch's bridge, without its kill_after wrapper.
    foxglove = Node(
        condition=IfCondition(LaunchConfiguration('foxglove')),
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        parameters=[{
            'address': '0.0.0.0',
            'port': 8765,
            'use_compression': False,
        }],
    )

    return LaunchDescription(args + [OpaqueFunction(function=lidar_actions),
                                   OpaqueFunction(function=mount_actions), foxglove])
