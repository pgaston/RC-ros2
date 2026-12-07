#!/usr/bin/env python3
from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler, TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node, SetRemap
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


# Outdoors (#47) visual SLAM's pose stepped up to 0.25 m in one frame (grass,
# 2026-12-02); a single step up to this is held briefly instead of restarting
# perception. Indoors none is tolerated (#25).
OUTDOOR_MAX_GLITCH_M = 0.3


def ui_actions(context):
    """The iPad UI (issue #33), unless ui:=false or Vizanti is not built here.
    Looked up first: a missing package would otherwise end the whole launch."""
    if LaunchConfiguration('ui').perform(context).lower() not in ('true', '1'):
        return []
    for package in ('vizanti_server', 'vizanti_cpp'):
        try:
            get_package_prefix(package)
        except PackageNotFoundError:
            return [LogInfo(msg=f'No iPad UI: {package} is not built (scripts/fetch_vizanti.sh).')]
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
        FindPackageShare('rc_hardware_control'), 'launch', 'ui.launch.py'])))]


def generate_launch_description():
    """The full stack: URDF, ros2_control, perception, Foxglove, Nav2, goal relay."""

    # 1. Robot State Publisher
    urdf_path = PathJoinSubstitution([
        FindPackageShare('rc_hardware_control'),
        'description', 'description.urdf.xacro'
    ])

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': ParameterValue(Command(['xacro ', urdf_path]), value_type=str),
            'use_sim_time': False,
            'publish_frequency': 30.0, # Force regular updates
            'ignore_timestamp': False,  # Keep this false to ensure VSLAM gets timed data
        }]
    )

    # Jetson Stats Node - publishes on top of /diagnostics
    jetson_stats_node = Node(
        package='isaac_ros_jetson_stats',
        executable='jtop',
        name='jetson_stats_node',
        output='screen',
        parameters=[{'interval': 0.5}],
        # arguments=['--ros-args', '--log-level', 'DEBUG'],
        # env={"RCUTILS_LOGGING_BUFFERED_STREAM": "1", "RCUTILS_LOGGING_SEVERITY": "DEBUG"}
    )

    robot_controllers = PathJoinSubstitution([
        FindPackageShare("rc_hardware_control"),
        "config",
        "steer_bot_hardware.yaml",
    ])

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            {'robot_description': ParameterValue(Command(['xacro ', urdf_path]), value_type=str)},
            {'use_sim_time': False},
            robot_controllers
        ],
        output="both",
        emulate_tty=True,
        remappings=[
            ("~/robot_description", "/robot_description"),
            # The Steering controller listens only to the velocity mux, never
            # to Nav2 or teleop directly (config/velocity_mux.yaml). Stamped
            # input; the mux publishes TwistStamped.
            ("/bicycle_steering_controller/reference", "/cmd_vel_mux"),
        ],
    )

    # Velocity mux: teleop over the perception hold over Nav2, zero when none is fresh.
    velocity_mux_node = Node(
        package='rc_hardware_control',
        executable='velocity_mux.py',
        name='velocity_mux',
        output='screen',
        parameters=[PathJoinSubstitution([
            FindPackageShare('rc_hardware_control'), 'config', 'velocity_mux.yaml'
        ])],
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
    )

    bicycle_steering_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["bicycle_steering_controller"],
    )

    delayed_bicycle_steering_controller_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[bicycle_steering_controller_spawner],
        )
    )



    # 2. Perception bring-up (perception.launch.py: camera, visual SLAM, nvblox),
    # run by the perception watchdog as its child. The watchdog holds the car
    # through the velocity mux while depth, visual SLAM odometry or the
    # occupancy grid is stale, and restarts the bring-up when it stalls or
    # exits (config/perception_watchdog.yaml, issue #14). Perception arguments
    # (camera_profile, obstacle_band_lower_edge, robot_frame) keep their
    # defaults; to override one, append name:=value to the watchdog's command.
    # camera_reset is the watchdog's own: it adds it after a start that never
    # came up. outdoor:=true reaches the bring-up through the command and also
    # lets the watchdog tolerate a single pose glitch (#47).
    # Respawned if it dies; the bring-up it ran is stopped with it.
    outdoor = LaunchConfiguration('outdoor')
    outdoor_is_true = ["str('", outdoor, "').lower() in ('true', '1')"]
    perception_watchdog_node = Node(
        package='rc_hardware_control',
        executable='perception_watchdog.py',
        name='perception_watchdog',
        output='screen',
        respawn=True,
        respawn_delay=2.0,
        parameters=[PathJoinSubstitution([
            FindPackageShare('rc_hardware_control'), 'config', 'perception_watchdog.yaml'
        ]), {
            'command': ['ros2', 'launch', 'rc_hardware_control', 'perception.launch.py',
                        ['outdoor:=', outdoor]],
            'pose.max_glitch_m': ParameterValue(PythonExpression(
                [f'{OUTDOOR_MAX_GLITCH_M} if ', *outdoor_is_true, ' else 0.0']), value_type=float),
        }],
    )

    # 6. Foxglove
    # Over the car's wifi link (~7 Mbit/s, issue #10) Foxglove gets only what
    # fits: no full-rate image, and a 5 Hz half-width JPEG from the camera
    # preview instead (issue #16).
    # foxglove_bridge 3.2.4 can hang on Ctrl-C with a client connected, and
    # launch then waited on it for minutes without escalating (2026-11-25).
    # kill_after.sh passes the Ctrl-C on and SIGKILLs the bridge 3 s later.
    # Off unless foxglove:=true: about a fifth of a core with a client connected,
    # and the iPad UI does not need it.
    foxglove_bridge_node = Node(
        condition=IfCondition(LaunchConfiguration('foxglove')),
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        prefix=[PathJoinSubstitution([
            FindPackagePrefix('rc_hardware_control'), 'lib', 'rc_hardware_control', 'kill_after.sh'
        ]), ' 3'],
        parameters=[{
            'address': '0.0.0.0',
            'port': 8765,
            # Websocket compression costs a third of a core on the Orin Nano
            # (bench, 2026-09-14) and starves the perception container.
            'use_compression': False,
            # Per-client queue before the bridge drops messages. At 100 MB a
            # bridge or link that fell behind queued seconds of data and the
            # camera view ran 4 s late (2026-09-14); the 10 MB default is still
            # over 10 s of backlog on the wifi link, so 1 MB.
            'send_buffer_limit': 1000000,
            # Each pattern must match the whole topic name (std::regex_match).
            # The full-rate images are left out: the infra stream alone is about
            # 20 Mbit/s and raw depth 24 MB/s (2026-09-16). For those on the
            # bench, run a second bridge by hand (README).
            'topic_whitelist': [
                            '^/tf', 
                            '/tf_static',
                            '/diagnostics.*',
                            '/camera_preview/image/compressed',   # 5 Hz, 424 px wide
                            '/plan',
                            '/local_plan',
                            '/cmd_vel',          # Nav2's output
                            '/cmd_vel_teleop',   # the Foxglove Teleop panel publishes here
                            '/cmd_vel_mux',      # what the Steering controller receives
                            '/cmd_vel_hold',     # the perception watchdog's hold
                            '/perception/status',
                            '/goal_relay/status',
                            '/session_bag/status',
                            '/goal_relay/cancel',   # the stop button (Publish panel, std_msgs/String)
                            '/goal_pose',
                            '/clicked_point',
                            '^/local_costmap/.*',
                            '^/global_costmap/.*',
                            '^/visual_slam/.*',
                            '^/nvblox_node/.*',   # includes the mesh, ~30 Mbit/s: leave it out of remote layouts
                        ],
            # /tf best effort. With a reliable /tf reader here, both /tf writers
            # (robot_state_publisher, visual SLAM) at times kept resending to
            # the bridge, ~5000 samples a second each, and heartbeating every
            # /tf reader: ~85k packets a second, 60% of a core here and 45%
            # more in perception (issue #17, captured 2026-09-16). A best-effort
            # reader gets no resends. A lost /tf sample is replaced ~20 ms
            # later. /tf_static is latched and rare, so it stays reliable.
            'best_effort_qos_topic_whitelist': ['/tf'],
            'min_qos_depth': 1,
            'max_qos_depth': 10
        }],
    )

    # 6b. rosbridge, for browser UIs (Vizanti on the iPad, issues #32, #33).
    # Runs beside foxglove_bridge: each speaks its own protocol. rosapi lets a
    # client list topics and services. Both get the same globs, which keep the
    # nvblox mesh (~30 Mbit/s) and the full-rate images off the wifi link, as
    # the Foxglove whitelist does. rosbridge matches with fnmatch globs, and
    # takes each list as one string.
    # /tf: rosbridge 2.0.4 reads it best effort, checked in a container
    # 2026-11-30, so it cannot cause the resends of #17.
    # services: rosbridge adds /rosapi/* to its own list whatever we pass. No
    # /vizanti/*: Vizanti's service handler starts and kills processes, and its
    # kill request goes through a shell. ui.launch.py does not run it either.
    # actions: none, or a client could send NavigateToPose itself, around the
    # Goal relay. A pattern that matches nothing, because rosbridge reads an
    # empty list as "allow all" when advertising. Same for params (rosapi).
    rosbridge_globs = {
        'topics_glob': "['/tf', '/tf_static', '/plan', '/local_plan', '/goal_pose', "
                       "'/clicked_point', '/cmd_vel_teleop', "
                       "'/goal_relay/*', '/perception/status', '/session_bag/status', "
                       "'/nvblox_node/static_occupancy_grid', '/local_costmap/costmap', "
                       "'/global_costmap/costmap', '/visual_slam/status', "
                       "'/visual_slam/tracking/odometry', '/camera_preview/image/compressed', "
                       "'/robot_description', "
                       "'/vizanti/tf_consolidated', '/vizanti/tf_static_consolidated']",
        'services_glob': "['/goal_relay/*', '/perception/reset', '/rosapi/*']",
        'params_glob': "['/none_allowed']",
    }
    kill_after = [PathJoinSubstitution([
        FindPackagePrefix('rc_hardware_control'), 'lib', 'rc_hardware_control', 'kill_after.sh'
    ]), ' 3']
    rosbridge_node = Node(
        package='rosbridge_server',
        executable='rosbridge_websocket',
        name='rosbridge_websocket',
        prefix=kill_after,
        parameters=[{
            'address': '0.0.0.0',
            'port': 9090,
            'actions_glob': "['/none_allowed']",
            # Off the websocket's own thread and bounded: a slow service
            # (/goal_relay/go waits up to 5 s for Nav2) must not hold up teleop.
            'call_services_in_new_thread': True,
            'default_call_service_timeout': 10.0,
            **rosbridge_globs,
        }],
    )
    rosapi_node = Node(
        package='rosapi',
        executable='rosapi_node',
        name='rosapi',
        prefix=kill_after,
        parameters=[rosbridge_globs],
    )

    # The camera view for Foxglove: visual SLAM's emitter-off infra1 stream,
    # which has no IR dots, cut to 5 Hz and 424 px wide (estimated under
    # 1 Mbit/s; measure on the car).
    # Outside the perception bring-up, so the watchdog's restarts leave it be;
    # it picks the stream up again when the camera returns.
    camera_preview_node = Node(
        package='rc_hardware_control',
        executable='camera_preview.py',
        name='camera_preview',
        output='screen',
        parameters=[{
            'input_topic': '/emitter_off/infra1/image_rect_raw',
            'output_topic': '/camera_preview/image/compressed',
            'rate_hz': 5.0,
            'max_width': 424,
            'jpeg_quality': 60,
        }],
    )

    # The flight recorder. Always on, because the run that needs it is the one
    # nobody expected to need it: a field session that ends in a knock leaves
    # nothing to debug afterwards otherwise. One CSV row every 30 s with the
    # depth, odometry and occupancy-grid rates, the Perception watchdog's
    # status, power, throttle events and temperatures, and the camera's USB
    # address -- which changes when the camera re-enumerates, so an
    # intermittent camera drop is visible after the fact. Status changes also
    # go to events_*.csv as they happen. ~/.ros is bind-mounted to
    # $ISAAC_ROS_WS/runs (docker/.isaac_ros_dev-dockerargs), so this outlives
    # the --rm container.
    # 30 s rather than the soak test's 10 s: this runs every session, and the
    # rates it reports are window averages, not a stall detector -- the
    # watchdog owns stall detection and its status changes are timestamped.
    soak_recorder_node = Node(
        package='rc_hardware_control',
        executable='soak_recorder.py',
        name='soak_recorder',
        output='log',
        parameters=[{'period_s': 30.0}],
    )

    # The drive recorder: a rosbag of what the car was told and what it
    # thought it was doing, every session, beside the soak recorder's CSVs.
    # The floor test of 2026-11-25 needed one after the fact twice: odometry
    # froze at speed and Nav2 drove on (#25), and /visual_slam/status had not
    # been kept, so whether tracking was lost could not be told.
    # Small topics only (about 85 MB an hour, measured 2026-11-29). No images. No /tf: a reliable
    # /tf reader made both /tf writers resend at ~5000 samples a second
    # (#17); odometry carries the pose. Ctrl-C closes the bag cleanly.
    SESSION_BAG_TOPICS = [
        '/visual_slam/tracking/odometry',
        '/visual_slam/status',
        '/perception/status',
        '/cmd_vel_teleop',
        '/cmd_vel_nav',
        '/cmd_vel',
        '/cmd_vel_hold',
        '/cmd_vel_mux',
        '/joint_states',
        '/goal_pose',
        '/clicked_point',
        '/goal_relay/status',
        '/plan',
    ]
    # session_bag.py runs the recorder, restarts it into a new bag if it dies,
    # and says so on /session_bag/status.
    session_bag_node = Node(
        package='rc_hardware_control',
        executable='session_bag.py',
        name='session_bag',
        output='screen',
        parameters=[{
            'topics': SESSION_BAG_TOPICS,
            'output_dir': '~/.ros/bags',
            'storage_config': PathJoinSubstitution([
                FindPackageShare('rc_hardware_control'), 'config', 'session_bag_mcap.yaml'
            ]),
        }],
    )

    # 7. Navigation2 (Nav2)
    # The behaviour tree parameters need absolute paths, so the params file is
    # rewritten with the installed location of the car-like tree. Both
    # navigators get it; see the note in the params file.
    car_like_tree = PathJoinSubstitution([
        FindPackageShare('rc_hardware_control'),
        'behavior_trees', 'navigate_to_pose_car_like.xml'
    ])
    nav2_params_file = RewrittenYaml(
        source_file=PathJoinSubstitution([
            FindPackageShare('rc_hardware_control'),
            'config', 'my_custom_nav2_params.yaml'
        ]),
        param_rewrites={
            'default_nav_to_pose_bt_xml': car_like_tree,
            'default_nav_through_poses_bt_xml': car_like_tree,
        },
        convert_types=True,
    )

    # Nav2's bt_navigator subscribes to /goal_pose itself (Humble hard-codes
    # it) and would start its own NavigateToPose Goal, skipping the relay's
    # admission checks and heading; the relay then preempts it. Move that
    # subscription out of the way so the relay stays the only client
    # (found on the floor 2026-11-25). Scoped: the remap reaches only Nav2.
    NAV2_GOAL_POSE_UNUSED = '/bt_navigator/goal_pose_unused'
    nav2_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('nav2_bringup'),
                'launch', 'navigation_launch.py'
            ])
        ),
        launch_arguments={
            'use_sim_time': 'False',
            'params_file': nav2_params_file,
            'use_bond': 'False',
            'log_level': 'WARN'
        }.items()
    )
    nav2_launch = GroupAction(
        scoped=True,
        actions=[SetRemap(src='/goal_pose', dst=NAV2_GOAL_POSE_UNUSED), nav2_include],
    )

    goal_pose_relay_node = Node(
        package='rc_hardware_control',
        executable='goal_pose_relay.py',
        name='goal_pose_relay',
        output='screen',
        # Admission, preemption and the status topic's vocabulary are in the
        # script's docstring.
        parameters=[{
            # ADR-0002. Nav2 itself plans in odom until #62; it turns a Goal in map
            # into odom through map -> odom, which visual SLAM publishes.
            'global_frame': 'map',
            'robot_frame': 'base_footprint',
            'action_name': 'navigate_to_pose',
            'status_topic': '/goal_relay/status',
            'occupancy_grid_topic': '/nvblox_node/static_occupancy_grid',   # what both costmaps read
            'perception_status_topic': '/perception/status',
        }],
    )


    return LaunchDescription([
        DeclareLaunchArgument('ui', default_value='true',
                              description='Serve the iPad UI (Vizanti) on port 5000'),
        DeclareLaunchArgument('foxglove', default_value='false',
                              description='Run foxglove_bridge on port 8765'),
        DeclareLaunchArgument('outdoor', default_value='false',
                              description='Outdoor perception (#47): IR emitter off, one pose glitch tolerated'),
        OpaqueFunction(function=ui_actions),
        robot_state_publisher_node,
        control_node,
        joint_state_broadcaster_spawner,
        delayed_bicycle_steering_controller_spawner,
        velocity_mux_node,
        jetson_stats_node,
        foxglove_bridge_node,
        rosbridge_node,
        rosapi_node,
        camera_preview_node,
        perception_watchdog_node,
        soak_recorder_node,
        session_bag_node,

        # Start Nav2 after the perception container (up at 4 s) so TFs are ready
        TimerAction(
            period=8.0,
            actions=[nav2_launch, goal_pose_relay_node]
        ),
    ])