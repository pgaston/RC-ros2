"""The traction calibration in the URDF against the speeds measured on the
floor (#27), and the speeds the rest of the stack commands against it. Repeats
the Hardware interface's mapping (compute_duty_cycle, pwm_ticks). Pure Python.
"""
import pathlib
import xml.etree.ElementTree as ET

import pytest
import yaml

from rc_hardware_control import vehicle_geometry as vg

PACKAGE_ROOT = pathlib.Path(__file__).resolve().parents[1]
CONFIG = PACKAGE_ROOT / 'config'
RADIUS = vg.load_properties()['wheel_radius']


@pytest.fixture(scope='module')
def traction():
    root = ET.parse(PACKAGE_ROOT / 'description' / 'description.urdf.xacro').getroot()
    joint = root.find("ros2_control/joint[@name='traction_joint']")
    return {p.get('name'): float(p.text) for p in joint.findall('param')}


@pytest.fixture(scope='module')
def nav2():
    return yaml.safe_load((CONFIG / 'my_custom_nav2_params.yaml').read_text())


def tick_of(speed_mps, p):
    """The PCA9685 count sent for a commanded speed, at 50 Hz."""
    wheel = abs(speed_mps) / RADIUS
    if wheel < p['input_deadband_rad_s']:
        throttle = 0.0
    else:
        wheel = max(wheel, p['min_wheel_speed_rad_s'])
        if speed_mps > 0.0:
            full, offset, cap = p['max_wheel_speed_rad_s'], p['forward_offset'], p['max_output']
        else:
            full, offset, cap = (p['max_reverse_wheel_speed_rad_s'], -p['reverse_offset'],
                                 p['reverse_max_output'])
        throttle = offset + min(wheel / full, 1.0) * (cap - offset)
    microseconds = 1500.0 + (throttle if speed_mps > 0.0 else -throttle) * 500.0
    return round(microseconds * 4096 * 50 / 1e6)


@pytest.mark.parametrize('speed, tick', [(0.59, 337), (1.1, 341), (-0.69, 297)])
def test_a_measured_speed_commands_the_pulse_it_was_measured_at(traction, speed, tick):
    assert tick_of(speed, traction) == tick


def test_the_slowest_speed_is_the_slowest_pulse_seen_to_move_the_car(traction):
    assert tick_of(0.1, traction) == 336
    assert tick_of(traction['min_wheel_speed_rad_s'] * RADIUS, traction) == 336


def test_a_command_inside_the_dead_band_is_neutral(traction):
    assert tick_of(0.05, traction) == tick_of(-0.05, traction) == 307


def test_nav2_cruises_at_the_pulse_it_was_tuned_with(traction, nav2):
    cap = nav2['controller_server']['ros__parameters']['FollowPath']['desired_linear_vel']
    assert tick_of(cap, traction) == 337


def test_nav2_never_commands_slower_than_the_car_drives(traction, nav2):
    follower = nav2['controller_server']['ros__parameters']['FollowPath']
    floor = traction['min_wheel_speed_rad_s'] * RADIUS
    assert follower['min_approach_linear_velocity'] >= floor - 1e-3


def test_nav2_reaches_and_leaves_full_speed_in_one_smoother_tick(nav2):
    smoother = nav2['velocity_smoother']['ros__parameters']
    for axis in (0, 2):
        step = smoother['max_accel'][axis] / smoother['smoothing_frequency']
        assert step >= smoother['max_velocity'][axis]
        assert smoother['max_decel'][axis] == -smoother['max_accel'][axis]


def test_recovery_reverses_within_the_cap_and_fast_enough_to_move(traction, nav2):
    tree = ET.parse(PACKAGE_ROOT / 'behavior_trees' / 'navigate_to_pose_car_like.xml')
    speed = float(tree.find('.//BackUp').get('backup_speed'))
    cap = nav2['velocity_smoother']['ros__parameters']['max_velocity'][0]
    assert traction['min_wheel_speed_rad_s'] * RADIUS <= speed <= cap


def test_the_watchdog_judges_every_command_that_moves_the_car(traction):
    doc = yaml.safe_load((CONFIG / 'perception_watchdog.yaml').read_text())
    slowest_judged = doc['perception_watchdog']['ros__parameters']['pose']['min_command_mps']
    assert slowest_judged == pytest.approx(traction['input_deadband_rad_s'] * RADIUS, abs=0.005)
    assert tick_of(slowest_judged, traction) != 307
