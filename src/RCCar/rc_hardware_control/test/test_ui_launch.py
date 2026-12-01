"""The iPad UI (issue #33): what ui.launch.py runs, and that the layout it serves
only uses what rosbridge passes and drives at the slow teleop speed."""
import ast
import fnmatch
import importlib.util
import json
import pathlib

import pytest
import yaml
from launch import LaunchContext
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters

PACKAGE = pathlib.Path(__file__).resolve().parents[1]


def nodes_of(name):
    spec = importlib.util.spec_from_file_location(name.replace('.', '_'), PACKAGE / 'launch' / name)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return {n.node_executable: n for n in module.generate_launch_description().entities
            if isinstance(n, Node)}


@pytest.fixture
def layout():
    return json.loads((PACKAGE / 'config' / 'vizanti_layout.json').read_text())


def test_no_second_rosbridge_and_no_process_service_handler():
    assert set(nodes_of('ui.launch.py')) == {'server.py', 'tf_consolidator'}


def test_the_layout_only_uses_what_rosbridge_passes(layout):
    bridge = nodes_of('rccarauto.launch.py')['rosbridge_websocket']
    (params,) = evaluate_parameters(LaunchContext(), bridge._Node__parameters)
    globs = ast.literal_eval(params['topics_glob']) + ast.literal_eval(params['services_glob'])
    topics = [w['topic'] for w in layout.values() if isinstance(w, dict) and 'topic' in w]
    assert topics
    for topic in topics:
        assert any(fnmatch.fnmatch(topic, g) for g in globs), topic


def test_every_configured_widget_is_on_the_bar(layout):
    ids = {w['id'] for w in layout['navbar']}
    assert set(layout) - {'navbar', 'view'} <= ids


def test_the_map_is_drawn_in_odom(layout):
    assert layout['settings_default']['fixed_frame'] == 'odom'   # ADR-0001


def test_the_joystick_is_slow_stops_on_release_and_feeds_the_mux(layout):
    stick = layout['teleop']
    assert stick['topic'] == '/cmd_vel_teleop'
    assert stick['vel_vert'] <= 0.115    # about 0.6 m/s real (#27)
    assert stick['instant_stop'] is True
    assert stick['accel_vert'] == 12     # 12 is "instant" in Vizanti


def test_stop_is_a_topic_not_a_service_call(layout):
    # rosbridge fails service calls that arrive together.
    assert layout['stop']['topic'] == '/goal_relay/cancel'


def test_reset_calls_the_watchdogs_reset_service(layout):
    config = yaml.safe_load((PACKAGE / 'config' / 'perception_watchdog.yaml').read_text())
    service = config['perception_watchdog']['ros__parameters']['reset_service']
    assert layout['perception_reset']['topic'] == service
    # Named in the layout, so a press works before the page has listed the services.
    assert layout['perception_reset']['typedict'][service] == 'std_srvs/srv/Trigger'


def test_stop_and_reset_are_not_next_to_each_other(layout):
    bar = [w['id'] for w in layout['navbar']]
    assert abs(bar.index('stop') - bar.index('perception_reset')) > 1


def ui_actions(ui):
    spec = importlib.util.spec_from_file_location(
        'full', PACKAGE / 'launch' / 'rccarauto.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations['ui'] = ui
    return module, context


def test_the_full_launch_includes_the_ui(monkeypatch):
    module, context = ui_actions('true')
    monkeypatch.setattr(module, 'get_package_prefix', lambda package: '/somewhere')
    (action,) = module.ui_actions(context)
    assert isinstance(action, module.IncludeLaunchDescription)


def test_ui_false_leaves_it_out():
    module, context = ui_actions('false')
    assert module.ui_actions(context) == []


def test_an_unbuilt_vizanti_does_not_stop_the_car_launching(monkeypatch):
    module, context = ui_actions('true')

    def missing(package):
        raise module.PackageNotFoundError(package)
    monkeypatch.setattr(module, 'get_package_prefix', missing)
    (action,) = module.ui_actions(context)
    assert isinstance(action, module.LogInfo)
