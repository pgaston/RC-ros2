"""The L2 IMU's startup offset from the floor (imu_leveling.py); pure numpy."""
import math

import numpy as np
import pytest

from rc_hardware_control.imu_leveling import (GRAVITY, LevelingError, accel_offset, angle_deg,
                                              fit_floor, is_still)

# The floor's normal and the cloud origin's height in session_20261228-084355.
UP = np.array([0.147, 0.043, -0.988]) / np.linalg.norm([0.147, 0.043, -0.988])
HEIGHT = 0.442


def plane(up, height, n=6000, half=1.5, seed=1):
    rng = np.random.default_rng(seed)
    a = np.cross(up, [0.0, 1.0, 0.0])
    a /= np.linalg.norm(a)
    b = np.cross(up, a)
    u, v = rng.uniform(-half, half, (2, n))
    return np.outer(u, a) + np.outer(v, b) - height * up + rng.normal(0, 0.005, (n, 3))


def tilted(up, degrees):
    side = np.cross(up, [0.0, 1.0, 0.0])
    side /= np.linalg.norm(side)
    return math.cos(math.radians(degrees)) * up + math.sin(math.radians(degrees)) * side


def test_the_floor_is_found_among_furniture_with_a_mount_a_little_off():
    bed = plane(UP, HEIGHT - 0.35, n=4000, half=0.6, seed=2)
    points = np.concatenate([plane(UP, HEIGHT), bed])
    normal, height = fit_floor(points, tilted(UP, 4.0), HEIGHT + 0.03)
    assert angle_deg(normal, UP) < 0.3
    assert height == pytest.approx(HEIGHT, abs=0.005)


def test_a_table_is_not_the_floor():
    with pytest.raises(LevelingError):
        fit_floor(plane(UP, HEIGHT - 0.3), UP, HEIGHT)


def test_a_surface_too_steep_for_the_mount_is_not_the_floor():
    with pytest.raises(LevelingError):
        fit_floor(plane(tilted(UP, 25.0), HEIGHT), UP, HEIGHT)


def test_a_narrow_strip_does_not_give_a_tilt():
    points = plane(UP, HEIGHT, n=60000)
    strip = points[np.abs(points[:, 1]) < 0.05]
    assert len(strip) > 1500
    with pytest.raises(LevelingError, match='strip'):
        fit_floor(strip, UP, HEIGHT)


def test_no_points_is_reported():
    with pytest.raises(LevelingError):
        fit_floor(np.zeros((0, 3)), UP, HEIGHT)


@pytest.mark.parametrize('mean', [(-0.35, 0.30, -10.05), (-0.24, 1.24, -10.06)])
def test_the_readings_before_and_after_the_power_cycle_both_come_out_level(mean):
    corrected = np.array(mean) - accel_offset(mean, UP)
    assert corrected == pytest.approx(GRAVITY * UP)


def test_an_error_beyond_anything_seen_is_refused():
    with pytest.raises(LevelingError, match='mount'):
        accel_offset(-10.0 * UP, UP)   # the L2 upright, the URDF upside down


def test_still_despite_the_spin_but_not_when_pushed_or_turned():
    rng = np.random.default_rng(0)
    accel = np.array([-0.35, 0.3, -10.05]) + rng.normal(0, 0.4, (750, 3))
    gyro = np.array([0.0, 0.0, -0.009]) + rng.normal(0, 0.02, (750, 3))
    assert is_still(accel, gyro)
    turning = gyro.copy()
    turning[300:500, 2] += 0.2
    assert not is_still(accel, turning)
    pushed = accel.copy()
    pushed[300:400, 0] += 1.0
    assert not is_still(pushed, gyro)
    assert not is_still(accel[:3], gyro[:3])
