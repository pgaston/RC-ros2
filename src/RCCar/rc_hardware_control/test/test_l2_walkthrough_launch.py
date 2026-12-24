"""The walkthrough recording preset (l2_walkthrough.launch.py, milestone 2): what
it hands the L2 recorder for a drive and for a calibration bag."""
import importlib.util
import pathlib

import pytest
from launch import LaunchContext
from launch.actions import IncludeLaunchDescription
from launch.utilities import perform_substitutions, normalize_to_list_of_substitutions

PACKAGE = pathlib.Path(__file__).resolve().parents[1]


@pytest.fixture
def module():
    spec = importlib.util.spec_from_file_location(
        'l2_walkthrough', PACKAGE / 'launch' / 'l2_walkthrough.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def passed(module, **overrides):
    """The arguments the preset passes to l2_record.launch.py, evaluated."""
    ctx = LaunchContext()
    for action in module.generate_launch_description().entities:
        if hasattr(action, 'default_value') and action.default_value is not None:
            ctx.launch_configurations[action.name] = ''.join(
                s.perform(ctx) for s in action.default_value)
    ctx.launch_configurations.update(overrides)
    (include,) = module.recorder(ctx)
    assert isinstance(include, IncludeLaunchDescription)
    assert 'l2_record.launch.py' in include.launch_description_source.location
    return {perform_substitutions(ctx, normalize_to_list_of_substitutions(k)):
            perform_substitutions(ctx, normalize_to_list_of_substitutions(v))
            for k, v in include.launch_arguments}


def test_a_drive_records_720p_jpeg_after_the_l2_spins_up(module):
    args = passed(module)
    assert args['color_profile'] == '1280x720x15'
    assert args['raw_color'] == 'false'
    assert float(args['record_delay']) >= 10
    assert args['output_dir'] == '~/.ros/bags/l2/walkthrough'


def test_the_l2_is_mounted_upside_down_and_tilted_down(module):
    args = passed(module)
    assert abs(float(args['mount_roll']) - 3.14159) < 1e-3
    assert 0.17 <= float(args['mount_pitch']) <= 0.35   # the bar's 10-20 deg


def test_mount_and_profile_can_be_overridden(module):
    args = passed(module, mount_x='0.21', color_profile='640x480x15')
    assert args['mount_x'] == '0.21'
    assert args['color_profile'] == '640x480x15'


def test_calibration_records_raw_colour_at_the_drive_resolution(module):
    drive, calibration = passed(module), passed(module, calibration='true')
    assert calibration['raw_color'] == 'true'
    assert calibration['color_profile'] == drive['color_profile']
    assert calibration['output_dir'] == '~/.ros/bags/l2/calibration'
