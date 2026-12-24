"""The L2 recording launch (l2_record.launch.py, #54): what the bag records, the
colour-only camera, and that the L2 bench launch is included."""
import importlib.util
import pathlib

import pytest
from launch import LaunchContext
from launch.actions import IncludeLaunchDescription
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters

PACKAGE = pathlib.Path(__file__).resolve().parents[1]


@pytest.fixture
def module():
    spec = importlib.util.spec_from_file_location(
        'l2_record', PACKAGE / 'launch' / 'l2_record.launch.py')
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


def recorded(module, **overrides):
    (node,) = module.recorder_actions(context(module, **overrides))
    assert node.node_executable == 'session_bag.py'
    (params,) = evaluate_parameters(LaunchContext(), node._Node__parameters)
    return params


def test_by_default_it_records_the_l2_tf_and_compressed_colour(module):
    topics = recorded(module)['topics']
    for topic in ('/unilidar/cloud', '/unilidar/imu', '/tf', '/tf_static',
                  '/camera/color/image_raw/compressed', '/camera/color/camera_info'):
        assert topic in topics
    assert '/camera/color/image_raw' not in topics


def test_raw_color_records_the_raw_image_instead(module):
    topics = recorded(module, raw_color='true')['topics']
    assert '/camera/color/image_raw' in topics
    assert '/camera/color/image_raw/compressed' not in topics


def test_without_the_camera_it_records_the_l2_alone(module):
    topics = recorded(module, camera='false')['topics']
    assert not [t for t in topics if t.startswith('/camera')]
    assert '/unilidar/cloud' in topics


def test_bags_go_under_ros_home_in_their_own_directory(module):
    params = recorded(module)
    assert params['output_dir'] == '~/.ros/bags/l2'
    assert params['storage_config'].endswith('session_bag_mcap.yaml')


def test_the_camera_streams_colour_only(module):
    params = module.camera_parameters('640x480x15')
    assert params['enable_color'] is True
    for stream in ('enable_depth', 'enable_infra1', 'enable_infra2', 'enable_gyro', 'enable_accel'):
        assert params[stream] is False
    assert params['depth_module.emitter_enabled'] == 0
    assert params['rgb_camera.color_profile'] == '640x480x15'
    assert params['rgb_camera.global_time_enabled'] is True


def test_the_camera_node_is_conditional_and_the_l2_launch_included(module):
    entities = module.generate_launch_description().entities
    (camera,) = [e for e in entities if isinstance(e, Node) and e.node_executable == 'realsense2_camera_node']
    ctx = context(module, camera='false')
    assert not camera.condition.evaluate(ctx)
    assert camera.condition.evaluate(context(module))
    (include,) = [e for e in entities if isinstance(e, IncludeLaunchDescription)]
    assert 'l2_test.launch.py' in include.launch_description_source.location


def test_record_delay_starts_the_bag_after_the_sensors(module):
    from launch.actions import TimerAction
    (timer,) = module.recorder_actions(context(module, record_delay='12'))
    assert isinstance(timer, TimerAction)
    assert float(timer.period) == 12.0
    (node,) = timer.actions
    assert node.node_executable == 'session_bag.py'


def test_no_delay_by_default(module):
    (node,) = module.recorder_actions(context(module))
    assert isinstance(node, Node)
