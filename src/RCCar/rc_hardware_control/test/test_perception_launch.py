"""Perception bring-up, v3 (#59): the L2 driver fixed to the car, Point-LIO and
lio_odometry.py, ending together when one exits. Runs under `colcon test` in
the container; needs launch and launch_ros.
"""
import importlib.util
import pathlib

import pytest
from launch import LaunchContext
from launch.actions import IncludeLaunchDescription, LogInfo, RegisterEventHandler
from launch.utilities import perform_substitutions
from launch_ros.actions import Node

PACKAGE_DIR = pathlib.Path(__file__).resolve().parents[1]
LAUNCH_DIR = PACKAGE_DIR / 'launch'
PERCEPTION = LAUNCH_DIR / 'perception.launch.py'


@pytest.fixture
def module():
    spec = importlib.util.spec_from_file_location('perception_launch', PERCEPTION)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def context(**configurations):
    ctx = LaunchContext()
    ctx.launch_configurations.update({'lio': 'true', 'level_imu': 'true', **configurations})
    return ctx


def test_the_driver_is_included_fixed_to_the_car_without_its_own_bridge(module):
    (driver,) = [e for e in module.generate_launch_description().entities
                 if isinstance(e, IncludeLaunchDescription)]
    assert 'l2_test.launch.py' in driver.launch_description_source.location
    ctx = context(**module.L2_ARGUMENTS)

    def text(part):
        if isinstance(part, str):
            return part
        return perform_substitutions(ctx, list(part) if isinstance(part, (list, tuple)) else [part])
    arguments = {text(k): text(v) for k, v in driver.launch_arguments}
    assert arguments['car_tree'] == 'true'
    assert arguments['foxglove'] == 'false'
    for name in module.L2_ARGUMENTS:
        assert name in arguments


def test_lio_runs_point_lio_off_the_tree_and_the_odometry_relay(module, monkeypatch):
    monkeypatch.setattr(module, 'get_package_prefix', lambda package: '/somewhere')
    actions = module.lio_actions(context())
    nodes = [a for a in actions if isinstance(a, Node)]
    assert [n.node_executable for n in nodes] == ['l2_imu_leveler.py', 'pointlio_mapping', 'lio_odometry.py']
    remaps = [tuple(perform_substitutions(LaunchContext(), list(p)) for p in r)
              for r in nodes[1]._Node__remappings]
    assert ('/tf', '/point_lio/tf') in remaps
    assert module.point_lio_parameters()['pcd_save.pcd_save_en'] is False   # else it writes into the source tree


def test_a_dead_node_ends_the_bring_up(module, monkeypatch):
    # The watchdog restarts the whole bring-up when its process exits.
    monkeypatch.setattr(module, 'get_package_prefix', lambda package: '/somewhere')
    actions = module.lio_actions(context())
    assert len([a for a in actions if isinstance(a, RegisterEventHandler)]) == 3


def test_point_lio_gets_the_leveled_imu_unless_told_otherwise(module, monkeypatch):
    monkeypatch.setattr(module, 'get_package_prefix', lambda package: '/somewhere')
    assert module.point_lio_parameters()['common.imu_topic'] == '/unilidar/imu_leveled'
    assert module.point_lio_parameters(level_imu=False)['common.imu_topic'] == '/unilidar/imu'
    nodes = [a for a in module.lio_actions(context(level_imu='false')) if isinstance(a, Node)]
    assert [n.node_executable for n in nodes] == ['pointlio_mapping', 'lio_odometry.py']


def test_lio_false_has_no_odometry(module):
    assert module.lio_actions(context(lio='false')) == []


def test_everything_that_measures_uses_the_corrected_cloud_and_bags_keep_the_raw_one(module):
    # With or without odometry: the costmaps and the watchdog need it too.
    entities = module.generate_launch_description().entities
    (corrector,) = [e for e in entities if isinstance(e, Node)]
    assert corrector.node_executable == 'l2_range_corrector.py'
    assert [e for e in entities if isinstance(e, RegisterEventHandler)], 'its death ends the bring-up'
    corrected = '/unilidar/cloud_corrected'
    assert module.point_lio_parameters()['common.lid_topic'] == corrected
    for name in ('config/my_custom_nav2_params.yaml', 'config/perception_watchdog.yaml', 'launch/sensors.launch.py'):
        lines = [line for line in (PACKAGE_DIR / name).read_text().splitlines() if '/unilidar/cloud' in line]
        assert lines
        for line in lines:
            assert corrected in line or '_accumulated' in line, (name, line)
    assert "'/unilidar/cloud'," in (LAUNCH_DIR / 'l2_record.launch.py').read_text()


def test_unbuilt_point_lio_is_reported_not_fatal(module, monkeypatch):
    def missing(package):
        raise module.PackageNotFoundError(package)
    monkeypatch.setattr(module, 'get_package_prefix', missing)
    (action,) = module.lio_actions(context())
    assert isinstance(action, LogInfo)


def test_no_camera_in_the_bring_up():
    text = PERCEPTION.read_text()
    for gone in ('realsense', 'visual_slam', 'nvblox', 'splitter', 'ComposableNode'):
        assert gone not in text, gone


def test_launch_directory_holds_only_the_known_launches():
    names = sorted(f.name for f in LAUNCH_DIR.glob('*.launch.py'))
    assert names == ['l2_record.launch.py', 'l2_test.launch.py', 'perception.launch.py',
                     'rccarauto.launch.py', 'sensors.launch.py', 'ui.launch.py']


def test_the_goal_relay_holds_goals_in_map():
    # ADR-0002 (superseding ADR-0001): Goals live in map.
    text = (LAUNCH_DIR / 'rccarauto.launch.py').read_text()
    relay = text[text.index('goal_pose_relay_node = Node('):]
    relay = relay[:relay.index('\n    )\n')]
    assert "'global_frame': 'map'," in relay
