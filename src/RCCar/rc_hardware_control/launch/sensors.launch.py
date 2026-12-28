#!/usr/bin/env python3
"""The v3 car without motor control: the L2 through the perception watchdog,
the RealSense in colour only, and optionally Nav2. No ros2_control and no
velocity mux (the PCA9685 is disconnected and the VESC is not fitted yet), so
nothing here can drive the car.

    ros2 launch rc_hardware_control sensors.launch.py                 # L2 + odometry, Vizanti
    ros2 launch rc_hardware_control sensors.launch.py nav:=true       # + Nav2: click a Goal, see the plan
    ros2 launch rc_hardware_control sensors.launch.py lio:=false      # the L2 driver alone
    ros2 launch rc_hardware_control sensors.launch.py record:=true    # also write an MCAP bag
    ros2 launch rc_hardware_control sensors.launch.py camera:=false   # no RealSense
    ros2 launch rc_hardware_control sensors.launch.py ui:=false       # no Vizanti

Runs the URDF (robot_state_publisher, with joint_state_publisher holding the
steering and wheel joints at zero, so the whole TF tree exists; the L2 is fixed
to base_link from Vehicle geometry, #57), jtop on /diagnostics, Foxglove on
8765, and the perception watchdog (#60), which runs the L2 bring-up
(perception.launch.py: driver, Point-LIO, lio_odometry.py), shows its state on
/perception/status and restarts it when the L2 cloud, IMU or odometry stall.
The camera and the bag come from l2_record.launch.py (lidar:=false).

Vizanti (http://<car>:5000, config/vizanti_sensors_layout.json; a browser
keeps its own layout: Settings > Reset Layout to default) shows the last 2 s
of the L2 cloud (cloud_accumulator.py), held in odom while the odometry runs,
a colour preview, the perception status with its RESET, and with nav:=true
the costmap, the plan, a Goal tool and STOP. Fixed frame odom to see the car move.

nav:=true (needs the odometry): Nav2 on the costmaps of my_custom_nav2_params.yaml
(an L2 obstacle band, interim until Traversability, #58, #62), and the Goal
relay. map -> odom is an identity until loop closure (#56). Nothing drives:
the controller's commands go nowhere, so a Goal is planned, then ends stuck.
"""
from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare
from nav2_common.launch import RewrittenYaml

LAYOUT = 'vizanti_sensors_layout.json'
PREVIEW = '/camera_preview/image/compressed'
ACCUMULATED = '/unilidar/cloud_accumulated'
POINT_LIO = 'point_lio'
# perception.launch.py's L2 arguments, passed to it through the watchdog's command.
L2_ARGUMENTS = {
    'transport': 'ethernet',
    'lidar_ip': '192.168.1.62',
    'local_ip': '192.168.1.2',
    'serial_port': '/dev/ttyACM0',
    'range_max': '30.0',
}

# What the browser may see; see the full launch's rosbridge for why each list
# is a glob string and why an empty list is never passed. Not the raw L2 cloud:
# one message is ~170 KB and only ~1/12 of the sweep, and Vizanti has no decay,
# so the browser gets the accumulator's thinned last few seconds instead.
ROSBRIDGE_GLOBS = {
    'topics_glob': str(['/tf', '/tf_static', '/robot_description', ACCUMULATED, PREVIEW,
                        '/session_bag/status', '/perception/status',
                        # nav:=true: the costmap, the plan, Goals and their answers.
                        '/global_costmap/costmap', '/plan', '/goal_pose', '/goal_relay/*',
                        '/vizanti/tf_consolidated', '/vizanti/tf_static_consolidated']),
    'services_glob': str(['/rosapi/*', '/goal_relay/*', '/perception/reset']),
    'params_glob': str(['/none_allowed']),
}


def package_file(*parts):
    return PathJoinSubstitution([FindPackageShare('rc_hardware_control'), *parts])


def is_true(context, name):
    return LaunchConfiguration(name).perform(context).lower() in ('true', '1')


def lio_running(context):
    """lio:=true and Point-LIO is built here."""
    if not is_true(context, 'lio'):
        return False
    try:
        get_package_prefix(POINT_LIO)
    except PackageNotFoundError:
        return False
    return True


def watchdog_actions(context):
    """The perception watchdog running the L2 bring-up. It watches the odometry
    only when there is one, else it would never call perception healthy."""
    lio = lio_running(context)
    transport = LaunchConfiguration('transport').perform(context)
    command = ['ros2', 'launch', 'rc_hardware_control', 'perception.launch.py',
               f"lio:={'true' if lio else 'false'}",
               *[f'{name}:={LaunchConfiguration(name).perform(context)}' for name in L2_ARGUMENTS]]
    actions = [] if lio or not is_true(context, 'lio') else [
        LogInfo(msg=f'No odometry: {POINT_LIO} is not built (scripts/fetch_point_lio.sh).')]
    return actions + [Node(
        package='rc_hardware_control',
        executable='perception_watchdog.py',
        name='perception_watchdog',
        output='screen',
        respawn=True,
        respawn_delay=2.0,
        parameters=[package_file('config', 'perception_watchdog.yaml'), {
            'command': command,
            'streams': ['cloud', 'imu', 'odometry'] if lio else ['cloud', 'imu'],
            # Over USB serial there is no Ethernet link to judge.
            'link_interface': 'enP8p1s0' if transport == 'ethernet' else '',
        }],
    )]


def accumulator_actions(context):
    """Vizanti's point cloud: the last decay_s of the L2, thinned to voxel_m.
    Held in odom when the odometry runs, so the points stay put while the L2 moves."""
    if not is_true(context, 'ui'):
        return []
    return [Node(
        package='rc_hardware_control',
        executable='cloud_accumulator.py',
        name='cloud_accumulator',
        output='screen',
        parameters=[{
            'input_topic': '/unilidar/cloud_corrected',
            'output_topic': ACCUMULATED,
            'target_frame': 'odom' if lio_running(context) else 'base_footprint',
            'decay_s': 2.0,
            'rate_hz': 2.0,
            # ~6k points, ~75 KB at 2 Hz (~1.2 Mbit/s); 0.05 m was ~20k, ~4.6 Mbit/s.
            'voxel_m': 0.1,
        }],
    )]


def nav_actions(context):
    """Nav2, the Goal relay and a fixed map -> odom; only with the odometry running."""
    if not is_true(context, 'nav'):
        return []
    if not lio_running(context):
        return [LogInfo(msg='No Nav2: nav:=true needs the odometry (lio:=true, Point-LIO built).')]
    car_like_tree = package_file('behavior_trees', 'navigate_to_pose_car_like.xml')
    params = RewrittenYaml(
        source_file=package_file('config', 'my_custom_nav2_params.yaml'),
        param_rewrites={'default_nav_to_pose_bt_xml': car_like_tree,
                        'default_nav_through_poses_bt_xml': car_like_tree},
        convert_types=True,
    )
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('nav2_bringup'), 'launch', 'navigation_launch.py'])),
        launch_arguments={'use_sim_time': 'False', 'params_file': params,
                          'use_bond': 'False', 'log_level': 'WARN'}.items(),
    )
    return [
        # Loop closure will publish this (#56); until then map and odom coincide.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_to_odom_tf',
            arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
        ),
        # As in the full launch: Nav2's own /goal_pose subscription moved aside,
        # so the Goal relay is the only NavigateToPose client.
        GroupAction(scoped=True, actions=[
            SetRemap(src='/goal_pose', dst='/bt_navigator/goal_pose_unused'), nav2]),
        Node(
            package='rc_hardware_control',
            executable='goal_pose_relay.py',
            name='goal_pose_relay',
            output='screen',
            parameters=[{
                'global_frame': 'map',   # ADR-0002
                'robot_frame': 'base_footprint',
                'action_name': 'navigate_to_pose',
                'status_topic': '/goal_relay/status',
                'occupancy_grid_topic': '/global_costmap/costmap',
                'perception_status_topic': '/perception/status',
            }],
        ),
    ]


def generate_launch_description():
    args = [
        DeclareLaunchArgument('lio', default_value='true',
                              description='false: the L2 driver alone, no odometry'),
        DeclareLaunchArgument('nav', default_value='false',
                              description='true runs Nav2 and the Goal relay on the L2 costmap'),
        DeclareLaunchArgument('ui', default_value='true',
                              description='false leaves out Vizanti and its rosbridge'),
        # l2_record.launch.py: the camera and the bag, not the L2 (the watchdog runs it).
        DeclareLaunchArgument('record', default_value='false',
                              description='true also records the L2, /tf and colour to MCAP'),
        DeclareLaunchArgument('lidar', default_value='false'),
        *[DeclareLaunchArgument(name, default_value=value) for name, value in L2_ARGUMENTS.items()],
    ]

    robot_description = ParameterValue(
        Command(['xacro ', package_file('description', 'description.urdf.xacro')]), value_type=str)
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'publish_frequency': 30.0}],
    )
    # Without ros2_control nothing publishes the steering and wheel joints.
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
    )
    jetson_stats = Node(
        package='isaac_ros_jetson_stats',
        executable='jtop',
        name='jetson_stats_node',
        output='screen',
        parameters=[{'interval': 0.5}],
    )
    camera_and_bag = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        package_file('launch', 'l2_record.launch.py')))

    kill_after = [PathJoinSubstitution([
        FindPackagePrefix('rc_hardware_control'), 'lib', 'rc_hardware_control', 'kill_after.sh'
    ]), ' 3']
    # Same settings as l2_test.launch.py's bridge.
    foxglove = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        prefix=kill_after,
        parameters=[{'address': '0.0.0.0', 'port': 8765, 'use_compression': False}],
    )

    # The UI: rosbridge for the browser, a small JPEG of the colour stream, Vizanti.
    ui = IfCondition(LaunchConfiguration('ui'))
    rosbridge = Node(
        condition=ui,
        package='rosbridge_server',
        executable='rosbridge_websocket',
        name='rosbridge_websocket',
        prefix=kill_after,
        parameters=[{'address': '0.0.0.0', 'port': 9090, 'actions_glob': "['/none_allowed']",
                     **ROSBRIDGE_GLOBS}],
    )
    rosapi = Node(
        condition=ui,
        package='rosapi',
        executable='rosapi_node',
        name='rosapi',
        prefix=kill_after,
        parameters=[ROSBRIDGE_GLOBS],
    )
    camera_preview = Node(
        condition=ui,
        package='rc_hardware_control',
        executable='camera_preview.py',
        name='camera_preview',
        output='screen',
        parameters=[{
            'input_topic': '/camera/color/image_raw',
            'output_topic': PREVIEW,
            'rate_hz': 5.0,
            'max_width': 424,
            'jpeg_quality': 60,
        }],
    )
    vizanti = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(package_file('launch', 'ui.launch.py')),
        launch_arguments={'layout': LAYOUT}.items(),
        condition=ui,
    )

    return LaunchDescription(args + [
        robot_state_publisher, joint_state_publisher, jetson_stats, camera_and_bag, foxglove,
        OpaqueFunction(function=watchdog_actions),
        OpaqueFunction(function=nav_actions),
        rosbridge, rosapi, camera_preview, OpaqueFunction(function=accumulator_actions), vizanti,
    ])
