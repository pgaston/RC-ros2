"""The launch without motor control (sensors.launch.py): the L2 bring-up under
the perception watchdog, the camera and bag without the L2, the URDF, Vizanti,
Nav2 only with odometry, and nothing that can drive."""
import ast
import fnmatch
import importlib.util
import json
import pathlib

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters

PACKAGE = pathlib.Path(__file__).resolve().parents[1]


def load():
    spec = importlib.util.spec_from_file_location(
        'sensors', PACKAGE / 'launch' / 'sensors.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def entities():
    return load().generate_launch_description().entities


def default(name):
    (arg,) = [e for e in entities() if isinstance(e, DeclareLaunchArgument) and e.name == name]
    return arg.default_value[0].text


def context(**overrides):
    ctx = LaunchContext()
    ctx.launch_configurations.update({'lio': 'true', 'nav': 'false', 'ui': 'true',
                                      **load().L2_ARGUMENTS, **overrides})
    return ctx


def params(node):
    """The node's inline parameters (a parameter file in the list is skipped)."""
    merged = {}
    for evaluated in evaluate_parameters(LaunchContext(), node._Node__parameters):
        if isinstance(evaluated, dict):
            merged.update(evaluated)
    return merged


def built(monkeypatch, module):
    monkeypatch.setattr(module, 'get_package_prefix', lambda package: '/somewhere')


def unbuilt(monkeypatch, module):
    def missing(package):
        raise module.PackageNotFoundError(package)
    monkeypatch.setattr(module, 'get_package_prefix', missing)


def test_defaults_odometry_no_nav_no_bag_and_the_l2_not_in_the_camera_launch():
    assert default('lio') == 'true'
    assert default('nav') == 'false'
    assert default('record') == 'false'
    assert default('lidar') == 'false'   # declared before the include: l2_record leaves the L2 out
    found = entities()
    lidar = next(i for i, e in enumerate(found) if isinstance(e, DeclareLaunchArgument) and e.name == 'lidar')
    include = next(i for i, e in enumerate(found) if isinstance(e, IncludeLaunchDescription)
                   and 'l2_record.launch.py' in e.launch_description_source.location)
    assert lidar < include


def test_nothing_here_can_drive_the_car():
    executables = {e.node_executable for e in entities() if isinstance(e, Node)}
    for driver in ('ros2_control_node', 'spawner', 'velocity_mux.py'):
        assert driver not in executables


def test_the_watchdog_runs_the_l2_bring_up_and_watches_the_odometry(monkeypatch):
    module = load()
    built(monkeypatch, module)
    (watchdog,) = module.watchdog_actions(context())
    assert watchdog.node_executable == 'perception_watchdog.py'
    p = params(watchdog)
    assert list(p['command'][:4]) == ['ros2', 'launch', 'rc_hardware_control', 'perception.launch.py']
    assert 'lio:=true' in p['command'] and 'transport:=ethernet' in p['command']
    assert list(p['streams']) == ['cloud', 'imu', 'odometry']
    assert p['link_interface'] == 'enP8p1s0'


def test_without_odometry_the_watchdog_does_not_wait_for_it(monkeypatch):
    module = load()
    built(monkeypatch, module)
    (watchdog,) = module.watchdog_actions(context(lio='false'))
    assert list(params(watchdog)['streams']) == ['cloud', 'imu']
    assert 'lio:=false' in params(watchdog)['command']
    unbuilt(monkeypatch, module)
    message, watchdog = module.watchdog_actions(context())
    assert isinstance(message, LogInfo)
    assert list(params(watchdog)['streams']) == ['cloud', 'imu']


def test_over_serial_there_is_no_link_to_judge(monkeypatch):
    module = load()
    built(monkeypatch, module)
    (watchdog,) = module.watchdog_actions(context(transport='serial'))
    assert params(watchdog)['link_interface'] == ''


def test_the_vizanti_cloud_is_held_in_odom_only_when_the_odometry_runs(monkeypatch):
    module = load()
    built(monkeypatch, module)
    (node,) = module.accumulator_actions(context())
    assert params(node)['target_frame'] == 'odom'
    (node,) = module.accumulator_actions(context(lio='false'))
    assert params(node)['target_frame'] == 'base_footprint'
    unbuilt(monkeypatch, module)
    (node,) = module.accumulator_actions(context())
    assert params(node)['target_frame'] == 'base_footprint'


def test_nav_needs_the_odometry_and_runs_nav2_the_relay_and_map_to_odom(monkeypatch):
    module = load()
    built(monkeypatch, module)
    actions = module.nav_actions(context(nav='true'))
    nodes = [a for a in actions if isinstance(a, Node)]
    assert sorted(n.node_executable for n in nodes) == ['goal_pose_relay.py', 'static_transform_publisher']
    relay = params([n for n in nodes if n.node_executable == 'goal_pose_relay.py'][0])
    assert relay['global_frame'] == 'map'
    assert relay['perception_status_topic'] == '/perception/status'
    assert relay['occupancy_grid_topic'] == '/global_costmap/costmap'
    assert any(type(a).__name__ == 'GroupAction' for a in actions)
    assert module.nav_actions(context()) == []
    (message,) = module.nav_actions(context(nav='true', lio='false'))
    assert isinstance(message, LogInfo)


def test_vizanti_gets_the_sensors_layout():
    (ui,) = [e for e in entities() if isinstance(e, IncludeLaunchDescription)
             and 'ui.launch.py' in e.launch_description_source.location]
    assert dict(ui.launch_arguments)['layout'] == load().LAYOUT


def test_the_sensors_layout_only_uses_what_rosbridge_passes():
    module = load()
    layout = json.loads((PACKAGE / 'config' / module.LAYOUT).read_text())
    globs = ast.literal_eval(module.ROSBRIDGE_GLOBS['topics_glob']) + \
        ast.literal_eval(module.ROSBRIDGE_GLOBS['services_glob'])
    topics = [w['topic'] for w in layout.values() if isinstance(w, dict) and 'topic' in w]
    for topic in (module.ACCUMULATED, module.PREVIEW, '/global_costmap/costmap', '/plan',
                  '/perception/status', '/perception/reset', '/goal_relay/cancel'):
        assert topic in topics, topic
    for topic in topics:
        assert any(fnmatch.fnmatch(topic, g) for g in globs), topic
    assert not any(fnmatch.fnmatch('/unilidar/cloud', g) for g in globs)   # too big for wifi
    assert set(layout) - {'navbar', 'view'} <= {w['id'] for w in layout['navbar']}
    bar = [w['id'] for w in layout['navbar']]
    assert abs(bar.index('stop') - bar.index('perception_reset')) > 1
