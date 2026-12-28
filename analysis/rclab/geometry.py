"""Frames, as in RC-ros2: base_footprint is on the floor under the axle midpoint,
x forward, z up. 'lidar' is unilidar_lidar (the cloud), 'imu' is unilidar_imu,
'camera' is the colour camera's optical frame (z forward, x right, y down).
T_a_b takes a point in b to a."""
import json

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

# Fixed by the L2's build (unitree_lidar_ros2.h): the axes are parallel.
T_IMU_LIDAR = np.eye(4)
T_IMU_LIDAR[:3, 3] = [0.007698, 0.014655, -0.00667]


def transform(rotation, translation):
    t = np.eye(4)
    t[:3, :3] = rotation.as_matrix() if isinstance(rotation, Rotation) else rotation
    t[:3, 3] = translation
    return t


def from_vector(v):
    """[x, y, z, qx, qy, qz, qw]"""
    return transform(Rotation.from_quat(v[3:7]), v[:3])


def to_vector(t):
    return [float(v) for v in (*t[:3, 3], *Rotation.from_matrix(t[:3, :3]).as_quat())]


def apply(t, points):
    return points @ t[:3, :3].T + t[:3, 3]


def lidar_mount(rig):
    """T_base_lidar of a rig (rig.py), or None if the bag was not made on the car."""
    return None if not rig.get('T_base_lidar') else from_vector(rig['T_base_lidar'])


def level_mount(mount, floor_normal, height):
    """The mount with its tilt and height replaced by a floor fitted in the
    cloud (unit normal in the lidar frame), keeping its heading and forward."""
    fix, _ = Rotation.align_vectors([[0, 0, 1]], [mount[:3, :3] @ floor_normal])
    return transform(fix.as_matrix() @ mount[:3, :3], [mount[0, 3], mount[1, 3], height])


# A camera looking along base x: optical z forward, x right, y down.
OPTICAL = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)


def guess_camera(rig):
    """T_lidar_camera from the URDF's tape measurements only: for a first look and
    as a starting point for calibration, not for depth labels."""
    mount = lidar_mount(rig)
    if mount is None or not rig.get('T_base_camera'):
        return None
    return np.linalg.inv(mount) @ from_vector(rig['T_base_camera']) @ transform(OPTICAL, [0, 0, 0])


def load_calibration(root, rig):
    """(T_lidar_camera, record) for a rig id, or (None, None)."""
    path = root / 'calibration' / f'{rig}.json'
    if not rig or not path.exists():
        return None, None
    record = json.loads(path.read_text())
    return from_vector(record['T_lidar_camera']), record


class Trajectory:
    """Poses T_odom_imu against time (ns), interpolated."""

    def __init__(self, path):
        rows = np.atleast_2d(np.loadtxt(path, delimiter=',', skiprows=1, dtype=str))
        self.ns = rows[:, 0].astype(np.int64)
        values = rows[:, 1:8].astype(float)
        self._t0 = self.ns[0]
        self._s = (self.ns - self._t0) / 1e9
        self.xyz = values[:, :3]
        self.rotations = Rotation.from_quat(values[:, 3:])
        self._slerp = Slerp(self._s, self.rotations)

    def seconds(self, ns):
        return (np.asarray(ns, np.int64) - self._t0) / 1e9

    def covers(self, ns):
        s = self.seconds(ns)
        return bool(self._s[0] <= s <= self._s[-1])

    def at(self, seconds):
        """(rotation matrices (N, 3, 3), positions (N, 3)); clamped at the ends."""
        s = np.clip(np.atleast_1d(seconds), self._s[0], self._s[-1])
        xyz = np.stack([np.interp(s, self._s, self.xyz[:, i]) for i in range(3)], axis=1)
        return self._slerp(s).as_matrix(), xyz

    def pose(self, ns):
        r, t = self.at(self.seconds(ns))
        return transform(r[0], t[0])

    def deskew(self, cloud):
        """The cloud's points in odom, each from where the lidar was when it was measured."""
        # 2 ms steps: far finer than the motion, far fewer than the points.
        step = np.round(cloud['time'] / 0.002).astype(int)
        steps, index = np.unique(step, return_inverse=True)
        r, t = self.at(self.seconds(cloud['stamp']) + steps * 0.002)
        body = apply(T_IMU_LIDAR, cloud['xyz'])
        return np.einsum('nij,nj->ni', r[index], body) + t[index]
