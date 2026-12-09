"""odom -> base_footprint from a lidar-inertial odometry's IMU pose.

Point-LIO reports the pose P(t) of the L2's IMU in its own world frame W:
gravity-aligned, with its origin where the IMU started. The car's odom frame is
instead where base_footprint started, with W's gravity-aligned z and the car's
starting heading, so the car starts at the origin facing +x and odom stays
level whatever the start tilt.

Pure numpy, no ROS: 4x4 homogeneous matrices. mount is the IMU's pose in
base_footprint (from the URDF/mount TF).
"""
import numpy as np


def pose_matrix(translation, rotation_xyzw):
    x, y, z, w = rotation_xyzw
    m = np.eye(4)
    m[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    m[:3, 3] = translation
    return m


def quaternion_xyzw(matrix):
    """The unit quaternion of a rotation matrix (top-left 3x3), w >= 0."""
    r = matrix[:3, :3]
    w = np.sqrt(max(0.0, 1.0 + r[0, 0] + r[1, 1] + r[2, 2])) / 2.0
    x = np.sqrt(max(0.0, 1.0 + r[0, 0] - r[1, 1] - r[2, 2])) / 2.0
    y = np.sqrt(max(0.0, 1.0 - r[0, 0] + r[1, 1] - r[2, 2])) / 2.0
    z = np.sqrt(max(0.0, 1.0 - r[0, 0] - r[1, 1] + r[2, 2])) / 2.0
    x = np.copysign(x, r[2, 1] - r[1, 2])
    y = np.copysign(y, r[0, 2] - r[2, 0])
    z = np.copysign(z, r[1, 0] - r[0, 1])
    q = np.array([x, y, z, w])
    return q / np.linalg.norm(q)


def yaw_only(matrix):
    """The same translation, with the rotation cut to its heading about z."""
    yaw = np.arctan2(matrix[1, 0], matrix[0, 0])
    out = np.eye(4)
    out[:2, :2] = [[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]]
    out[:3, 3] = matrix[:3, 3]
    return out


class OdomFrame:
    """Fixes odom at the first pose given, then maps IMU poses to base_footprint in odom."""

    def __init__(self, mount):
        self._mount_inv = np.linalg.inv(mount)
        self._world_to_odom = None

    def base_in_odom(self, imu_in_world):
        base_in_world = imu_in_world @ self._mount_inv
        if self._world_to_odom is None:
            self._world_to_odom = np.linalg.inv(yaw_only(base_in_world))
        return self._world_to_odom @ base_in_world


class JumpGuard:
    """Latches once the pose moves faster than max_speed_mps between two poses,
    or once two poses are more than max_gap_s apart.

    Point-LIO that loses the cloud (a gap while the L2 spins up, a dropped
    link) coasts on the IMU and comes back metres to kilometres off, and does
    not recover by itself: seen live 2026-12-09, reproduced with a 10 s gap on a
    bench bag (27 m). Once tripped it stays tripped; restarting the bring-up is
    the Perception watchdog's job (#60). Poses with no time between them are
    not judged. The gap check is the one that catches the bench-bag case: the
    odometry comes once per scan, so it is silent during the gap and its first
    pose after it is 27 m away but 10 s later, under any speed limit.
    """

    def __init__(self, max_speed_mps, max_gap_s):
        self._max_speed = max_speed_mps
        self._max_gap = max_gap_s
        self._last = None
        self.tripped = None   # the reason, once tripped

    def check(self, stamp_s, position):
        if self.tripped:
            return False
        position = np.asarray(position, dtype=float)
        if self._last is not None:
            last_s, last_position = self._last
            dt = stamp_s - last_s
            if dt > self._max_gap:
                self.tripped = f'odometry stopped for {dt:.2f} s (> {self._max_gap:g})'
                return False
            if dt > 0.0:
                speed = np.linalg.norm(position - last_position) / dt
                if speed > self._max_speed:
                    self.tripped = (f'odometry jumped {np.linalg.norm(position - last_position):.2f} m '
                                    f'in {dt:.2f} s ({speed:.1f} m/s > {self._max_speed:g})')
                    return False
        self._last = (stamp_s, position)
        return True
