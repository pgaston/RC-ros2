"""Vehicle geometry is owned once, by the xacro properties. Every value the
stack derives from it must match. Pure Python plus PyYAML; runs on the host.
"""
import math
import pathlib

import pytest
import yaml

from rc_hardware_control import l2_range
from rc_hardware_control import vehicle_geometry as vg

PACKAGE_ROOT = pathlib.Path(__file__).resolve().parents[1]
CONFIG = PACKAGE_ROOT / 'config'


@pytest.fixture(scope='module')
def props():
    return vg.load_properties()


@pytest.fixture(scope='module')
def steering():
    doc = yaml.safe_load((CONFIG / 'steer_bot_hardware.yaml').read_text())
    return doc['bicycle_steering_controller']['ros__parameters']


@pytest.fixture(scope='module')
def nav2():
    return yaml.safe_load((CONFIG / 'my_custom_nav2_params.yaml').read_text())


def footprint_of(costmap_params):
    return [tuple(p) for p in yaml.safe_load(costmap_params['footprint'])]


def test_measured_properties_are_present(props):
    for name in ('wheel_radius', 'wheelbase', 'track_width', 'chassis_length',
                 'chassis_width', 'ground_clearance', 'steer_max_angle'):
        assert props[name] > 0, name


def test_steering_controller_uses_the_measured_wheel(props, steering):
    assert steering['wheelbase'] == pytest.approx(props['wheelbase'])
    assert steering['front_wheel_radius'] == pytest.approx(props['wheel_radius'])
    assert steering['rear_wheel_radius'] == pytest.approx(props['wheel_radius'])


def test_both_costmaps_use_the_chassis_footprint(props, nav2):
    expected = [(pytest.approx(x), pytest.approx(y)) for x, y in vg.footprint(props)]
    local = nav2['local_costmap']['local_costmap']['ros__parameters']
    global_ = nav2['global_costmap']['global_costmap']['ros__parameters']
    assert footprint_of(local) == expected
    assert footprint_of(global_) == expected


def test_planner_turning_radius_respects_the_physical_floor(props, nav2):
    planner = nav2['planner_server']['ros__parameters']['GridBased']
    assert planner['minimum_turning_radius'] >= vg.minimum_turning_radius_floor(props)


def test_physical_turning_radius_floor_of_the_carried_over_lock(props):
    # TRX-4 wheelbase with the v2 car's steering lock. Replace with the
    # TRX-4's own turning circle once it is measured.
    assert vg.minimum_turning_radius_floor(props) == pytest.approx(0.51, abs=0.01)


def test_the_obstacle_band_reaches_above_the_mast(props):
    # Anything lower than the mast top and above the band would be driven into.
    assert vg.OBSTACLE_BAND_UPPER_EDGE > props['overall_height']


def test_arrival_tolerance_is_one_car_length(props, nav2):
    checker = nav2['controller_server']['ros__parameters']['general_goal_checker']
    assert checker['xy_goal_tolerance'] == pytest.approx(vg.arrival_tolerance(props))


@pytest.mark.parametrize('name', ['local_costmap', 'global_costmap'])
def test_the_l2_obstacle_band_starts_at_the_tallest_climbable_step(props, nav2, name):
    band = nav2[name][name]['ros__parameters']['obstacle_layer']['l2']
    assert band['min_obstacle_height'] == pytest.approx(vg.max_step_height(props), abs=1e-4)
    assert band['max_obstacle_height'] == pytest.approx(vg.OBSTACLE_BAND_UPPER_EDGE)
    assert band['topic'] == l2_range.CORRECTED_CLOUD


def test_nav2_reads_the_l2_odometry(nav2):
    for node in ('bt_navigator', 'controller_server', 'velocity_smoother'):
        assert nav2[node]['ros__parameters']['odom_topic'] == '/odom'


def test_path_follower_speed_is_the_speed_cap(nav2):
    # The velocity smoother clamps linear and angular speed separately. A
    # follower asking for more than the cap gets its speed cut and its turn
    # rate kept, so the car turns tighter than the follower meant.
    follower = nav2['controller_server']['ros__parameters']['FollowPath']
    smoother = nav2['velocity_smoother']['ros__parameters']
    assert follower['desired_linear_vel'] == pytest.approx(smoother['max_velocity'][0])


def test_turn_rate_caps_hold_the_planner_turning_radius_at_the_speed_cap(nav2):
    radius = nav2['planner_server']['ros__parameters']['GridBased']['minimum_turning_radius']
    follower = nav2['controller_server']['ros__parameters']['FollowPath']
    smoother = nav2['velocity_smoother']['ros__parameters']
    cap = smoother['max_velocity'][0]
    assert follower['max_angular_vel'] == pytest.approx(follower['desired_linear_vel'] / radius, abs=1e-3)
    assert smoother['max_velocity'][2] == pytest.approx(cap / radius, abs=1e-3)
    assert smoother['min_velocity'][2] == pytest.approx(-cap / radius, abs=1e-3)


# --- v3: the L2 and Traversability limits (#57) ---

def test_the_l2_joint_is_the_measured_mount(props):
    xyz, rpy, parent = vg.joint_origin('unilidar_joint', props)
    expected_xyz, expected_rpy = vg.l2_mount(props)
    assert parent == 'base_link'
    assert xyz == pytest.approx(expected_xyz)
    assert rpy == pytest.approx(expected_rpy)


def _rotation(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (f(a) for a in (roll, pitch, yaw) for f in (math.cos, math.sin))
    return ((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp, cp * sr, cp * cr))


def test_the_l2_hangs_dome_down_with_its_x_forward(props):
    _, rpy, _ = vg.joint_origin('unilidar_joint', props)
    rot = _rotation(*rpy)
    assert rot[2][2] < -0.8            # +z, out through the dome, points down
    assert rot[0][0] > 0.8             # +x, away from the cable, points forward
    assert rot[2][0] == pytest.approx(-math.sin(props['l2_pitch']))   # positive pitch: front edge lower


def test_the_parked_floor_is_level_through_the_l2_mount(props):
    # Floor plane fitted in the cloud frame of session_20261228-084355 (car
    # parked): its upward normal, and the cloud origin's height above it, as the
    # driver gave it. Its distances need the range correction; its angles do not.
    normal, height = (0.147, 0.043, -0.988), 0.442
    _, rpy, _ = vg.joint_origin('unilidar_joint', props)
    up = _rotation(*rpy)[2]            # base_link's z in the cloud frame
    assert sum(u * n for u, n in zip(up, normal)) > math.cos(math.radians(1.5))
    floor_point = [-height * n for n in normal]
    corrected = -sum(p * n for p, n in zip(l2_range.correct([floor_point])[0], normal))
    assert props['l2_face_height'] == pytest.approx(corrected, abs=0.015)


def test_the_cloud_origin_is_the_measured_mounting_face(props):
    xyz, rpy, _ = vg.joint_origin('unilidar_joint', props)
    offset, _, _ = vg.joint_origin('unilidar_lidar_joint', props)
    face = [xyz[i] + sum(r * o for r, o in zip(row, offset)) for i, row in enumerate(_rotation(*rpy))]
    assert face == pytest.approx(
        [props['l2_face_forward'], 0.0, props['l2_face_height'] - props['wheel_radius']])


def test_the_l2_sits_above_the_chassis(props):
    # Below the chassis roof the car's own body would fill the cloud.
    assert props['l2_height'] > props['ground_clearance'] + props['chassis_height']


def test_the_cloud_frame_is_offset_from_the_l2_body_as_the_driver_has_it(props):
    xyz, rpy, parent = vg.joint_origin('unilidar_lidar_joint', props)
    assert parent == 'unilidar_imu'
    # unilidar_sdk2's ROS 2 driver broadcasts exactly this unilidar_imu -> unilidar_lidar.
    assert xyz == pytest.approx((0.007698, 0.014655, -0.00667))
    assert rpy == pytest.approx((0.0, 0.0, 0.0))


def test_a_step_the_car_climbs_never_exceeds_the_ground_clearance(props):
    assert 0 < vg.max_step_height(props) <= props['ground_clearance']
    assert vg.max_step_height(props) <= props['wheel_radius']


def test_the_max_slope_is_a_plausible_angle(props):
    assert 0 < vg.max_slope(props) < math.radians(45)
