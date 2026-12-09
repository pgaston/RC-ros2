"""The L2 bench test (l2_test.launch.py): transport settings, mount TF, and that
an unbuilt driver logs a message instead of ending the launch."""
import importlib.util
import pathlib

import pytest
from launch import LaunchContext
from launch.actions import LogInfo
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters

PACKAGE = pathlib.Path(__file__).resolve().parents[1]


@pytest.fixture
def module():
    spec = importlib.util.spec_from_file_location(
        'l2_test', PACKAGE / 'launch' / 'l2_test.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def context(module, **overrides):
    """A context holding every declared argument's default, plus overrides."""
    ctx = LaunchContext()
    for action in module.generate_launch_description().entities:
        if hasattr(action, 'default_value') and action.default_value is not None:
            ctx.launch_configurations[action.name] = ''.join(
                s.perform(ctx) for s in action.default_value)
    ctx.launch_configurations.update(overrides)
    return ctx


def lidar_params(module, monkeypatch, **overrides):
    monkeypatch.setattr(module, 'get_package_prefix', lambda package: '/somewhere')
    (node,) = module.lidar_actions(context(module, **overrides))
    assert isinstance(node, Node)
    (params,) = evaluate_parameters(LaunchContext(), node._Node__parameters)
    return params


def test_ethernet_is_the_default_and_uses_factory_addresses(module, monkeypatch):
    params = lidar_params(module, monkeypatch)
    assert (params['initialize_type'], params['work_mode']) == (2, 0)
    assert params['lidar_ip'] == '192.168.1.62'
    assert params['local_ip'] == '192.168.1.2'


def test_serial_sets_the_serial_work_mode_bit(module, monkeypatch):
    params = lidar_params(module, monkeypatch, transport='serial')
    assert (params['initialize_type'], params['work_mode']) == (1, 8)


def test_an_unknown_transport_is_reported_not_run(module, monkeypatch):
    monkeypatch.setattr(module, 'get_package_prefix', lambda package: '/somewhere')
    (action,) = module.lidar_actions(context(module, transport='wifi'))
    assert isinstance(action, LogInfo)


def test_an_unbuilt_driver_does_not_stop_the_launch(module, monkeypatch):
    def missing(package):
        raise module.PackageNotFoundError(package)
    monkeypatch.setattr(module, 'get_package_prefix', missing)
    (action,) = module.lidar_actions(context(module))
    assert isinstance(action, LogInfo)


def static_tfs(module, **overrides):
    """(parent, child) of each static TF the mount publishes."""
    ctx = context(module, **overrides)
    pairs = []
    for tf in module.mount_actions(ctx):
        args = [perform_substitutions(ctx, normalize_to_list_of_substitutions(a))
                for a in tf._Node__arguments]
        pairs.append((args[args.index('--frame-id') + 1], args[args.index('--child-frame-id') + 1]))
    return pairs


def test_the_mount_tf_parents_the_driver_frames(module):
    assert static_tfs(module) == [('base_link', 'unilidar_imu_initial')]


def test_on_the_car_the_urdf_has_the_mount(module):
    assert static_tfs(module, car_tree='true') == []


def test_on_the_car_the_drivers_tf_is_kept_off_the_tree(module, monkeypatch):
    monkeypatch.setattr(module, 'get_package_prefix', lambda package: '/somewhere')
    (node,) = module.lidar_actions(context(module, car_tree='true'))
    assert ('/tf', '/unilidar/tf') in [
        tuple(perform_substitutions(LaunchContext(), list(part)) for part in r)
        for r in node._Node__remappings]
    (bench,) = module.lidar_actions(context(module))
    assert not bench._Node__remappings
