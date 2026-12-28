"""Full launch: what Foxglove can reach over the car's wifi link (issues #10, #16).
Runs under `colcon test` in the container; needs launch, launch_ros and nav2_common.
"""
import ast
import fnmatch
import importlib.util
import pathlib
import re

import pytest
from launch import LaunchContext
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters

LAUNCH_DIR = pathlib.Path(__file__).resolve().parents[1] / 'launch'
PREVIEW_TOPIC = '/camera_preview/image/compressed'


def load(name):
    spec = importlib.util.spec_from_file_location(name.replace('.', '_'), LAUNCH_DIR / name)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def nodes():
    description = load('rccarauto.launch.py').generate_launch_description()
    return {n.node_executable: n for n in description.entities if isinstance(n, Node)}


def params_of(node):
    # Humble's Node keeps its parameters private.
    (evaluated,) = evaluate_parameters(LaunchContext(), node._Node__parameters)
    return evaluated


def bridge_passes(bridge, topic):
    # foxglove_bridge whole-matches each pattern (std::regex_match).
    return any(re.fullmatch(p, topic) for p in params_of(bridge)['topic_whitelist'])


def test_the_preview_reads_the_colour_stream(nodes):
    preview = params_of(nodes['camera_preview.py'])
    assert preview['input_topic'] == '/camera/color/image_raw'
    assert preview['output_topic'] == PREVIEW_TOPIC
    assert preview['rate_hz'] == 5.0
    assert preview['max_width'] == 424


def test_the_bridge_passes_the_preview_and_no_full_rate_image(nodes):
    bridge = nodes['foxglove_bridge']
    assert bridge_passes(bridge, PREVIEW_TOPIC)
    for full_rate in ('/camera/color/image_raw', '/camera/color/image_raw/compressed',
                      '/unilidar/cloud', '/unilidar/cloud_corrected'):
        assert not bridge_passes(bridge, full_rate), full_rate


@pytest.mark.parametrize('argument, runs', [(None, False), ('false', False), ('true', True)])
def test_foxglove_runs_only_when_asked_for(argument, runs):
    description = load('rccarauto.launch.py').generate_launch_description()
    context = LaunchContext()
    if argument is not None:
        context.launch_configurations['foxglove'] = argument
    for entity in description.entities:
        if getattr(entity, 'name', None) == 'foxglove':
            entity.visit(context)   # applies the default, as ros2 launch does
    (bridge,) = [e for e in description.entities
                 if isinstance(e, Node) and e.node_executable == 'foxglove_bridge']
    assert bridge.condition.evaluate(context) is runs


def test_the_bridge_drops_messages_past_one_megabyte_queued(nodes):
    assert params_of(nodes['foxglove_bridge'])['send_buffer_limit'] == 1000000


def test_the_bridge_still_passes_what_driving_needs(nodes):
    bridge = nodes['foxglove_bridge']
    for topic in ('/tf', '/tf_static', '/plan', '/clicked_point', '/goal_relay/status',
                  '/cmd_vel_teleop', '/local_costmap/costmap', '/global_costmap/costmap',
                  '/perception/status'):
        assert bridge_passes(bridge, topic), topic


def test_the_bridge_takes_tf_best_effort_and_tf_static_reliably(nodes):
    # A reliable /tf reader in the bridge that stalls makes both /tf writers
    # resend to it and heartbeat every /tf reader, ~85k packets a second
    # (issue #17). /tf_static is latched and rare, so it stays reliable.
    patterns = params_of(nodes['foxglove_bridge'])['best_effort_qos_topic_whitelist']
    assert any(re.fullmatch(p, '/tf') for p in patterns)
    assert not any(re.fullmatch(p, '/tf_static') for p in patterns)


def test_the_flight_recorder_runs_in_every_session(nodes):
    # The run that needs the recorder is the one nobody expected to need it, so
    # it is not a second window the operator has to remember. Its ~/.ros output
    # is bind-mounted out of the --rm container by
    # docker/.isaac_ros_dev-dockerargs.
    assert params_of(nodes['soak_recorder.py'])['period_s'] == 30.0


def test_only_the_goal_relay_hears_goal_pose():
    # bt_navigator subscribes to /goal_pose on its own; the launch remaps it
    # away inside a scoped group around the Nav2 include, outside of which the
    # relay keeps /goal_pose.
    from launch.actions import GroupAction, IncludeLaunchDescription, TimerAction
    from launch_ros.actions import SetRemap
    description = load('rccarauto.launch.py').generate_launch_description()
    timers = [e for e in description.entities if isinstance(e, TimerAction)]
    groups = [a for t in timers for a in t.actions if isinstance(a, GroupAction)]
    (nav2,) = [g for g in groups
               if any(isinstance(a, IncludeLaunchDescription) for a in g.get_sub_entities())]
    context = LaunchContext()
    remaps = [(a._SetRemap__src, a._SetRemap__dst) for a in nav2.get_sub_entities()
              if isinstance(a, SetRemap)]
    resolved = [tuple(''.join(x.perform(context) for x in part) for part in r) for r in remaps]
    assert ('/goal_pose', '/bt_navigator/goal_pose_unused') in resolved
    relays = [a for t in timers for a in t.actions
              if isinstance(a, Node) and a.node_executable == 'goal_pose_relay.py']
    assert relays, 'the relay starts beside Nav2, outside its remap scope'


def test_every_session_records_a_bag_with_the_odometry_and_no_tf(nodes):
    # #25: what the odometry did when the car froze must be told afterwards.
    # /tf stays out: a reliable /tf reader caused #17.
    params = params_of(nodes['session_bag.py'])
    topics = list(params['topics'])
    assert not any('visual_slam' in t for t in topics)
    for wanted in ('/odom', '/perception/status',
                   '/cmd_vel_nav', '/cmd_vel_mux', '/goal_relay/status'):
        assert wanted in topics, wanted
    assert '/tf' not in topics and not any('image' in t for t in topics)
    assert params['storage_config'].endswith('session_bag_mcap.yaml')


def test_the_bridge_shows_whether_the_drive_is_being_recorded(nodes):
    assert bridge_passes(nodes['foxglove_bridge'], '/session_bag/status')


def rosbridge_passes(node, key, name):
    # rosbridge takes each glob list as one string and matches with fnmatch.
    return any(fnmatch.fnmatch(name, g) for g in ast.literal_eval(params_of(node)[key]))


def test_rosbridge_serves_browser_uis_beside_foxglove(nodes):
    # #32: Vizanti speaks rosbridge, not the Foxglove protocol.
    bridge = params_of(nodes['rosbridge_websocket'])
    assert bridge['port'] == 9090 and bridge['address'] == '0.0.0.0'
    assert 'rosapi_node' in nodes
    assert bridge.get('port') != params_of(nodes['foxglove_bridge'])['port']


def test_rosbridge_passes_what_the_ipad_ui_needs(nodes):
    bridge = nodes['rosbridge_websocket']
    for topic in ('/tf', '/tf_static', '/plan', '/goal_pose', '/clicked_point',
                  '/cmd_vel_teleop', '/goal_relay/status', '/goal_relay/cancel',
                  '/perception/status', '/global_costmap/costmap',
                  '/camera_preview/image/compressed'):
        assert rosbridge_passes(bridge, 'topics_glob', topic), topic
    assert rosbridge_passes(bridge, 'services_glob', '/goal_relay/stop')
    assert rosbridge_passes(bridge, 'services_glob', '/perception/reset')
    assert not rosbridge_passes(bridge, 'services_glob', '/perception_watchdog/set_parameters')


def test_rosbridge_keeps_the_raw_cloud_and_full_rate_images_off_the_link(nodes):
    for node in ('rosbridge_websocket', 'rosapi_node'):
        for topic in ('/unilidar/cloud', '/unilidar/cloud_corrected', '/camera/color/image_raw',
                      '/camera/color/image_raw/compressed', '/cmd_vel', '/cmd_vel_mux'):
            assert not rosbridge_passes(nodes[node], 'topics_glob', topic), (node, topic)


def test_rosbridge_lets_no_client_around_the_goal_relay(nodes):
    # An unset or empty actions_glob lets a client send NavigateToPose itself.
    bridge = nodes['rosbridge_websocket']
    assert ast.literal_eval(params_of(bridge)['actions_glob'])
    assert not rosbridge_passes(bridge, 'actions_glob', '/navigate_to_pose')


def test_rosbridge_passes_vizanti_transforms_but_not_its_process_services(nodes):
    bridge = nodes['rosbridge_websocket']
    for topic in ('/vizanti/tf_consolidated', '/vizanti/tf_static_consolidated'):
        assert rosbridge_passes(bridge, 'topics_glob', topic), topic
    for service in ('/vizanti/node/kill', '/vizanti/node/start', '/vizanti/set_node_parameter'):
        assert not rosbridge_passes(bridge, 'services_glob', service), service


def test_a_slow_service_does_not_hold_up_teleop(nodes):
    bridge = params_of(nodes['rosbridge_websocket'])
    assert bridge['call_services_in_new_thread'] is True
    assert bridge['default_call_service_timeout'] > 0.0


def test_the_watchdog_runs_the_l2_bring_up():
    description = load('rccarauto.launch.py').generate_launch_description()
    (dog,) = [n for n in description.entities
              if isinstance(n, Node) and n.node_executable == 'perception_watchdog.py']
    p = evaluate_parameters(LaunchContext(), dog._Node__parameters)[-1]
    assert list(p['command']) == ['ros2', 'launch', 'rc_hardware_control', 'perception.launch.py']


def test_the_camera_comes_without_the_l2_or_a_bag_and_map_meets_odom(nodes):
    from launch.actions import IncludeLaunchDescription
    description = load('rccarauto.launch.py').generate_launch_description()
    (camera,) = [e for e in description.entities if isinstance(e, IncludeLaunchDescription)
                 and 'l2_record.launch.py' in e.launch_description_source.location]
    arguments = {k if isinstance(k, str) else k[0].text: v if isinstance(v, str) else v[0].text
                 for k, v in camera.launch_arguments}
    assert arguments == {'lidar': 'false', 'record': 'false'}
    assert 'static_transform_publisher' in nodes


def test_no_v2_perception_left():
    text = (LAUNCH_DIR / 'rccarauto.launch.py').read_text()
    for gone in ('nvblox_node', '/visual_slam/', 'emitter_off', 'outdoor'):
        assert gone not in text, gone
