#!/usr/bin/env python3
"""Bench test for the Unitree L2 lidar, the v3 main sensor. Runs only the L2
driver, a static TF placing it on the car, and (by default) Foxglove, so it can
run on the current car without touching the full launch.

    ros2 launch rc_hardware_control l2_test.launch.py
    ros2 launch rc_hardware_control l2_test.launch.py transport:=serial
    ros2 launch rc_hardware_control l2_test.launch.py mount_pitch:=0.5   # tilted down

The mount defaults are the L2's pose on the car from Vehicle geometry (the
l2_* properties in description.urdf.xacro). Override them for a handheld or
bench recording, e.g. mount_roll:=0 mount_pitch:=0 mount_x:=0 mount_z:=0.

In Foxglove (ws://<car>:8765) set the fixed frame to unilidar_imu_initial and
add /unilidar/cloud. The driver publishes unilidar_imu_initial -> unilidar_imu
(the L2's own IMU attitude) and unilidar_imu -> unilidar_lidar; this launch adds
<parent_frame> -> unilidar_imu_initial for where the L2 sits.

Needs the driver built first: scripts/fetch_unilidar.sh, then
colcon build --packages-up-to unitree_lidar_ros2 rc_hardware_control.
"""
from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from rc_hardware_control import vehicle_geometry

PACKAGE = 'unitree_lidar_ros2'

# initialize_type and work_mode per transport (unilidar_sdk2 README, 3.2).
# work_mode bit 3 picks serial; the other bits stay 0: 180 deg FOV, 3D, IMU on,
# spins at power-on. The L2 ships in Ethernet mode.
TRANSPORTS = {
    'ethernet': {'initialize_type': 2, 'work_mode': 0},
    'serial': {'initialize_type': 1, 'work_mode': 8},
}


def mount_defaults(props=None):
    """The L2 mount pose in base_link, from Vehicle geometry. base_link sits at
    axle height (wheel_radius above the floor); l2_height is above the floor.
    The driver's unilidar_imu_initial frame is placed at the scan-window centre;
    the IMU sits a few centimetres from it inside the L2."""
    props = props if props is not None else vehicle_geometry.load_properties()
    return {
        'mount_x': props['l2_forward'],
        'mount_y': 0.0,
        'mount_z': props['l2_height'] - props['wheel_radius'],
        'mount_roll': props['l2_roll'],
        'mount_pitch': props['l2_pitch'],
        'mount_yaw': 0.0,
    }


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
    return [Node(
        package=PACKAGE,
        executable='unitree_lidar_ros2_node',
        name='unitree_lidar',
        output='screen',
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


def generate_launch_description():
    mount = mount_defaults()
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
        DeclareLaunchArgument('mount_x', default_value=f"{mount['mount_x']:.4f}"),
        DeclareLaunchArgument('mount_y', default_value=f"{mount['mount_y']:.4f}"),
        DeclareLaunchArgument('mount_z', default_value=f"{mount['mount_z']:.4f}"),
        DeclareLaunchArgument('mount_roll', default_value=f"{mount['mount_roll']:.4f}",
                              description='radians; pi is upside down'),
        DeclareLaunchArgument('mount_pitch', default_value=f"{mount['mount_pitch']:.4f}",
                              description='radians, positive tilts the L2 down'),
        DeclareLaunchArgument('mount_yaw', default_value=f"{mount['mount_yaw']:.4f}"),
        DeclareLaunchArgument('foxglove', default_value='true',
                              description="false if the full launch's bridge is already up"),
    ]

    mount_tf = Node(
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
    )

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

    return LaunchDescription(args + [OpaqueFunction(function=lidar_actions), mount_tf, foxglove])
