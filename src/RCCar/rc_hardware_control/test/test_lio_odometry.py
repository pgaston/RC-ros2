"""odom -> base_footprint from Point-LIO's IMU pose: pure numpy."""
import numpy as np

from rc_hardware_control.lio_odometry import OdomFrame, pose_matrix, quaternion_xyzw, yaw_only


def rot_z(yaw):
    return (0.0, 0.0, np.sin(yaw / 2), np.cos(yaw / 2))


def rot_y(pitch):
    return (0.0, np.sin(pitch / 2), 0.0, np.cos(pitch / 2))


MOUNT = pose_matrix((0.1, 0.0, 0.2), (0.0, 0.0, 0.0, 1.0))   # IMU 10 cm ahead, 20 cm up


def test_the_car_starts_at_the_origin_facing_x():
    frame = OdomFrame(MOUNT)
    start = pose_matrix((5.0, -2.0, 0.3), rot_z(1.0))   # wherever Point-LIO's world put it
    assert np.allclose(frame.base_in_odom(start), np.eye(4), atol=1e-9)


def test_driving_forward_one_metre_is_plus_x_in_odom():
    frame = OdomFrame(MOUNT)
    start = pose_matrix((0.0, 0.0, 0.0), rot_z(np.pi / 2))      # world heading +y
    frame.base_in_odom(start)
    later = pose_matrix((0.0, 1.0, 0.0), rot_z(np.pi / 2))      # one metre along +y in world
    assert np.allclose(frame.base_in_odom(later)[:3, 3], [1.0, 0.0, 0.0], atol=1e-9)


def test_turning_in_place_about_the_car_keeps_base_footprint_still():
    frame = OdomFrame(MOUNT)
    imu_start = pose_matrix((0.0, 0.0, 0.0), (0, 0, 0, 1)) @ MOUNT
    frame.base_in_odom(imu_start)
    turned = pose_matrix((0.0, 0.0, 0.0), rot_z(0.5)) @ MOUNT    # the IMU swings round the base
    out = frame.base_in_odom(turned)
    assert np.allclose(out[:3, 3], 0.0, atol=1e-9)
    assert np.isclose(np.arctan2(out[1, 0], out[0, 0]), 0.5)


def test_odom_stays_level_when_the_car_starts_tilted():
    frame = OdomFrame(MOUNT)
    tilted = pose_matrix((0.0, 0.0, 0.0), rot_y(0.2)) @ MOUNT
    out = frame.base_in_odom(tilted)
    assert np.allclose(out[:3, 3], 0.0, atol=1e-9)
    assert np.allclose(out[:3, :3], pose_matrix((0, 0, 0), rot_y(0.2))[:3, :3], atol=1e-9)


def test_quaternion_round_trip():
    for q in (rot_z(2.5), rot_y(-0.7), (0.1826, 0.3651, 0.5477, 0.7303)):
        q = np.array(q) / np.linalg.norm(q)
        back = quaternion_xyzw(pose_matrix((0, 0, 0), q))
        assert np.allclose(back, q * np.sign(q[3]), atol=1e-6)


def test_yaw_only_drops_tilt_and_keeps_translation():
    m = pose_matrix((1.0, 2.0, 3.0), rot_y(0.4)) @ pose_matrix((0, 0, 0), rot_z(0.3))
    y = yaw_only(m)
    assert np.allclose(y[:3, 3], [1.0, 2.0, 3.0])
    assert np.isclose(y[2, 2], 1.0)


def test_the_guard_passes_walking_speed():
    from rc_hardware_control.lio_odometry import JumpGuard
    guard = JumpGuard(max_speed_mps=5.0, max_gap_s=1.0)
    for i in range(20):
        assert guard.check(i * 0.083, (i * 0.1, 0.0, 0.0))   # 1.2 m/s
    assert guard.tripped is None


def test_the_guard_latches_on_a_jump():
    from rc_hardware_control.lio_odometry import JumpGuard
    guard = JumpGuard(max_speed_mps=5.0, max_gap_s=1.0)
    assert guard.check(0.0, (0.0, 0.0, 0.0))
    assert not guard.check(0.1, (3.7, 1.2, 26.6))           # the 10 s gap on the bench bag
    assert 'jumped' in guard.tripped
    assert not guard.check(0.2, (0.0, 0.0, 0.0))            # stays tripped


def test_the_guard_ignores_poses_with_no_time_between():
    from rc_hardware_control.lio_odometry import JumpGuard
    guard = JumpGuard(max_speed_mps=5.0, max_gap_s=1.0)
    assert guard.check(1.0, (0.0, 0.0, 0.0))
    assert guard.check(1.0, (0.5, 0.0, 0.0))


def test_the_guard_latches_on_a_gap_even_at_a_plausible_speed():
    from rc_hardware_control.lio_odometry import JumpGuard
    guard = JumpGuard(max_speed_mps=5.0, max_gap_s=1.0)
    assert guard.check(0.0, (0.0, 0.0, 0.0))
    assert not guard.check(10.0, (3.7, 1.2, 26.6))          # 2.7 m/s, but 10 s of silence
    assert 'stopped' in guard.tripped
