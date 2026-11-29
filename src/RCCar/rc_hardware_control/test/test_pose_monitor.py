"""Pose monitor: the jump and no-motion rules, and a replay of the drives and
the covered-camera push recorded on 2026-11-29 (test/data). Pure Python.
"""
import math
import pathlib

import pytest

from rc_hardware_control.pose_monitor import Limits, PoseMonitor

DATA = pathlib.Path(__file__).resolve().parent / 'data'


def drive(monitor, seconds, speed_of, command=0.115, nav=None, start=0.0, x=0.0):
    """Commands at 20 Hz and poses at about 15 Hz. (first no-motion time or None, end, x)"""
    t, n, first = start, 0, None
    while t < start + seconds:
        monitor.command('nav', command if nav is None else nav, t)
        monitor.command('mux', command, t)
        if n % 4 != 3:
            x += speed_of(t) * 0.0667
            assert monitor.odometry(t, x, 0.0, 0.0, t) is None
        if first is None and monitor.no_motion(t):
            first = t
        t, n = t + 0.05, n + 1
    return first, t, x


def test_a_moving_car_is_believed():
    assert drive(PoseMonitor(), 5.0, lambda t: 0.0 if t < 0.27 else 0.6)[0] is None


def test_a_pose_that_never_moves_is_caught_a_second_after_the_command():
    first, _, _ = drive(PoseMonitor(), 3.0, lambda t: 0.0)
    assert 0.95 <= first <= 1.2


def test_a_pose_that_freezes_mid_drive_is_caught_in_well_under_a_second():
    monitor = PoseMonitor()
    first, end, x = drive(monitor, 2.0, lambda t: 0.6)
    assert first is None
    first, _, _ = drive(monitor, 2.0, lambda t: 0.0, start=end, x=x)
    assert first - end <= 0.65


def test_reverse_gets_longer_for_the_esc_sequence():
    first, _, _ = drive(PoseMonitor(), 4.0, lambda t: 0.0, command=-0.1)
    assert 1.95 <= first <= 2.2


@pytest.mark.parametrize('mux, nav', [(0.0, 0.115), (0.115, 0.0), (0.115, -0.1), (0.05, 0.05), (0.0, 0.0)])
def test_no_motion_needs_nav2_and_the_mux_driving_the_same_way(mux, nav):
    # A paused Goal (teleop at zero), teleop driving alone, and a command too
    # slow to move the car are all allowed to stand still.
    assert drive(PoseMonitor(), 4.0, lambda t: 0.0, command=mux, nav=nav)[0] is None


def test_silent_commands_do_not_count_as_driving():
    monitor = PoseMonitor()
    monitor.command('nav', 0.115, 0.0)
    monitor.command('mux', 0.115, 0.0)
    for i in range(1, 60):
        monitor.odometry(i / 15, 0.0, 0.0, 0.0, i / 15)
        assert monitor.no_motion(i / 15) is None


def test_a_jump_is_caught_on_the_pose_that_jumps():
    monitor = PoseMonitor()
    assert monitor.odometry(0.0, 1.02, 0.0, 0.0, 0.0) is None
    assert 'jumped' in monitor.odometry(0.067, -0.63, 0.0, 0.0, 0.067)


def test_the_jump_seen_in_issue_25_is_caught_if_it_was_one_frame():
    monitor = PoseMonitor()
    monitor.odometry(0.0, 0.76, 0.0, 0.0, 0.0)
    assert 'jumped' in monitor.odometry(0.067, 0.90, 0.0, 0.0, 0.067)


def test_a_dropped_frame_is_not_a_jump():
    monitor = PoseMonitor()
    monitor.odometry(0.0, 0.0, 0.0, 0.0, 0.0)
    assert monitor.odometry(0.667, 0.40, 0.0, 0.0, 0.667) is None


def test_a_pose_that_is_not_finite_is_a_jump():
    assert PoseMonitor().odometry(0.0, math.nan, 0.0, 0.0, 0.0) is not None


def test_after_a_reset_the_new_origin_is_not_a_jump():
    monitor = PoseMonitor()
    monitor.odometry(0.0, 5.0, 0.0, 0.0, 0.0)
    monitor.reset()
    assert monitor.odometry(0.067, 0.0, 0.0, 0.0, 0.067) is None


def test_the_rules_can_be_turned_off():
    monitor = PoseMonitor(Limits(max_speed_mps=0.0, min_motion_m=0.0))
    assert drive(monitor, 3.0, lambda t: 0.0)[0] is None
    assert monitor.odometry(9.0, 50.0, 0.0, 0.0, 9.0) is None


def replay(name):
    """[(t, reason)] over every segment, each with a fresh monitor; and how far it was driven."""
    trips, monitor, driven = [], None, 0
    for line in (DATA / f'{name}.csv').read_text().splitlines():
        kind, *values = line.split(',')
        if kind == 'segment':
            monitor = PoseMonitor()
            continue
        v = [float(a) for a in values]
        if kind == 'odom':
            reasons = (monitor.odometry(v[1], v[2], v[3], v[4], v[0]), monitor.no_motion(v[0]))
            trips += [(v[0], r) for r in reasons if r]
        else:
            monitor.command(kind, v[1], v[0])
            driven += kind == 'nav' and abs(v[1]) > 0.07
    return trips, driven


@pytest.mark.parametrize('name', ['drive_1_15m', 'drives_1_2m'])
def test_the_recorded_good_drives_do_not_trip(name):
    trips, driven = replay(name)
    assert driven > 20, 'the replay contains a drive'
    assert trips == []


def test_the_covered_camera_trips_before_the_pose_is_lost():
    trips, _ = replay('covered_camera')
    assert 65.8 <= trips[0][0] <= 66.1 and 'jumped' in trips[0][1], trips[:3]
