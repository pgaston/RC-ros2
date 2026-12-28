#!/usr/bin/env python3
"""Perception bring-up, v3 (#59): the L2 driver, l2_range_corrector.py,
l2_imu_leveler.py, Point-LIO and lio_odometry.py.

    odom -> base_footprint and /odom from the L2 cloud and IMU (Point-LIO, #56)
    the L2 fixed to base_link by the URDF (Vehicle geometry, #57)
    /unilidar/cloud_corrected, the cloud with this L2's range error taken out;
    /unilidar/cloud stays as the driver gives it, for the bags

Interface (launch arguments):
  transport     ethernet (default) or serial; passed to l2_test.launch.py, as
                are lidar_ip, local_ip, serial_port and range_max
  lio           false runs the driver alone: no odometry
  l2_range_divisor  what the L2's distances are divided by (l2_range.py);
                1.0 turns the correction off
  level_imu     false gives Point-LIO the L2's raw IMU. By default
                l2_imu_leveler.py corrects it from the floor first, which needs
                the car parked on level floor for a few seconds at each start;
                there is no odometry, and the car is held, until it has.

Run by the perception watchdog (rccarauto.launch.py, sensors.launch.py), which
holds the car while its streams are stale and restarts it when it stalls or
exits. Any node here that exits ends the whole bring-up, so the watchdog sees
one exit and restarts everything together: Point-LIO cannot pick up again
after the driver restarts, and lio_odometry.py stops for good after a jump.

The elevation map and Traversability (#58) join here. Loop closure (#56)
will publish map -> odom; until then the launches publish it as an identity.
"""
from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from rc_hardware_control.l2_range import CORRECTED_CLOUD, DIVISOR

POINT_LIO = 'point_lio'
# l2_test.launch.py's arguments that this one passes through.
L2_ARGUMENTS = {
    'transport': 'ethernet',
    'lidar_ip': '192.168.1.62',
    'local_ip': '192.168.1.2',
    'serial_port': '/dev/ttyACM0',
    'range_max': '30.0',
}


def is_true(value):
    return str(value).lower() in ('true', '1')


def point_lio_parameters(level_imu=True):
    """Overrides on the package's own unilidar_l2.yaml: its launch file's
    values, frames of its own, and nothing written into the source tree."""
    return {
        'common.lid_topic': CORRECTED_CLOUD,
        'common.imu_topic': '/unilidar/imu_leveled' if level_imu else '/unilidar/imu',
        'use_imu_as_input': False,
        'prop_at_freq_of_imu': True,
        'check_satu': True,
        'init_map_size': 10,
        'point_filter_num': 1,
        'space_down_sample': True,
        # 0.1 m (the package's L2 launch) took a full core on a bench bag.
        'filter_size_surf': 0.2,
        'filter_size_map': 0.2,
        'cube_side_length': 1000.0,
        'runtime_pos_log_enable': False,
        # Its world and IMU frames, on its own /tf (remapped): lio_odometry.py
        # publishes the car's odom -> base_footprint from its odometry topic.
        'odom_header_frame_id': 'lio_world',
        'odom_child_frame_id': 'lio_imu',
        'pcd_save.pcd_save_en': False,
        'publish.path_en': False,
        'publish.scan_publish_en': False,
        # Once per scan (~12 Hz), not at IMU rate (~850 Hz of /odom and TF on a bag).
        'odometry.publish_odometry_without_downsample': False,
    }


def point_lio_built():
    try:
        get_package_prefix(POINT_LIO)
    except PackageNotFoundError:
        return False
    return True


def corrector_actions():
    corrector = Node(
        package='rc_hardware_control',
        executable='l2_range_corrector.py',
        name='l2_range_corrector',
        output='screen',
        parameters=[{'divisor': ParameterValue(LaunchConfiguration('l2_range_divisor'), value_type=float)}],
    )
    return [corrector, end_with(corrector)]


def lio_actions(context):
    """Point-LIO and lio_odometry.py, or a message if Point-LIO is not built here."""
    if not is_true(LaunchConfiguration('lio').perform(context)):
        return []
    if not point_lio_built():
        return [LogInfo(msg=f'No odometry: {POINT_LIO} is not built (scripts/fetch_point_lio.sh).')]
    level_imu = is_true(LaunchConfiguration('level_imu').perform(context))
    leveler = [Node(
        package='rc_hardware_control',
        executable='l2_imu_leveler.py',
        name='l2_imu_leveler',
        output='screen',
    )] if level_imu else []
    nodes = leveler + [
        Node(
            package=POINT_LIO,
            executable='pointlio_mapping',
            name='point_lio',
            output='screen',
            remappings=[('/tf', '/point_lio/tf')],
            parameters=[
                PathJoinSubstitution([FindPackageShare(POINT_LIO), 'config', 'unilidar_l2.yaml']),
                point_lio_parameters(level_imu),
            ],
        ),
        Node(
            package='rc_hardware_control',
            executable='lio_odometry.py',
            name='lio_odometry',
            output='screen',
            parameters=[{'odometry_topic': '/aft_mapped_to_init', 'imu_frame': 'unilidar_imu'}],
        ),
    ]
    return nodes + [end_with(node) for node in nodes]


def end_with(node):
    """When node exits, end the whole bring-up."""
    return RegisterEventHandler(OnProcessExit(target_action=node, on_exit=[
        LogInfo(msg='A perception node exited; ending the bring-up for the watchdog to restart.'),
        EmitEvent(event=Shutdown(reason='a perception node exited')),
    ]))


def generate_launch_description():
    args = [DeclareLaunchArgument(name, default_value=value) for name, value in L2_ARGUMENTS.items()]
    args.append(DeclareLaunchArgument('lio', default_value='true',
                                      description='false: the L2 driver alone, no odometry'))
    args.append(DeclareLaunchArgument('level_imu', default_value='true',
                                      description="false: Point-LIO gets the L2's raw IMU"))

    args.append(DeclareLaunchArgument('l2_range_divisor', default_value=str(DIVISOR),
                                      description="divides the L2's distances; 1.0: as the driver gives them"))

    # The driver, fixed to the car: its attitude TF off /tf, the mount from the URDF.
    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('rc_hardware_control'), 'launch', 'l2_test.launch.py'])),
        launch_arguments={**{name: LaunchConfiguration(name) for name in L2_ARGUMENTS},
                          'car_tree': 'true', 'foxglove': 'false'}.items(),
    )

    return LaunchDescription(args + [driver, *corrector_actions(), OpaqueFunction(function=lio_actions)])
