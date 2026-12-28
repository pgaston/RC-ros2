"""The L2 IMU's accelerometer error at this power-up, from the floor.

Upside down on the car, the L2's IMU puts "up" 5 to 10 deg away from the floor
its own cloud sees, by an amount that holds steady while it is powered and
changes at a power cycle (bags of 2026-12-28). Point-LIO takes its world from
the IMU, so the floor came out sloping. A fixed correction would be wrong after
the next power-up; this measures it each time, with the car parked.

The error is taken as a constant offset on the accelerometer: its mean reading
less gravity along the floor's normal. The floor must be level: a parked slope
goes into the offset, and shows as a tilt once the car turns round on it.

Pure numpy, no ROS. RawImu reads and corrects a serialized sensor_msgs/Imu in
place: decoding and encoding 250 a second in Python took a quarter of a core.
The IMU and cloud axes are parallel (the driver's TF).
"""
import struct

import numpy as np

GRAVITY = 9.81


class LevelingError(Exception):
    """Why no correction could be found."""


def is_still(accel, gyro, blocks=10, max_gyro_rps=0.03, max_accel_spread=0.6):
    """Whether the readings (N, 3) are of a parked car. Block means, because the
    L2's own spin shakes single readings by about 0.4 m/s^2. Parked bags reach
    0.018 rad/s and 0.43 m/s^2; pushed or lifted, 1.8 and 3.5."""
    if len(accel) < blocks:
        return False
    means = lambda v: np.array([b.mean(axis=0) for b in np.array_split(np.asarray(v), blocks)])  # noqa: E731
    accel, gyro = means(accel), means(gyro)
    return bool(np.abs(gyro).max() < max_gyro_rps
                and np.ptp(accel, axis=0).max() < max_accel_spread)


def fit_floor(points, up, height, max_tilt_deg=12.0, max_height_error_m=0.12,
              inlier_m=0.02, min_inliers=1500, min_spread_m=0.2, trials=400):
    """(unit normal pointing up, height of the cloud's origin above it) of the
    floor in the cloud's frame. up and height are what the URDF's mount says;
    a plane further from them than the limits is not the floor.
    Raises LevelingError if there is no such plane."""
    points = np.asarray(points, dtype=float)
    up = np.asarray(up, dtype=float) / np.linalg.norm(up)
    along = points @ up
    radius = np.linalg.norm(points - np.outer(along, up), axis=1)
    near = (radius > 0.35) & (radius < 2.5)
    # Within reach of a floor that far off in height and tilt.
    slack = max_height_error_m + radius * np.tan(np.radians(max_tilt_deg))
    points = points[near & (np.abs(along + height) < slack)]
    if len(points) < min_inliers:
        raise LevelingError(f'only {len(points)} points where the floor should be')

    rng = np.random.default_rng(0)
    sample = points[rng.permutation(len(points))[:5000]]
    best, best_count = None, 0
    for _ in range(trials):
        a, b, c = sample[rng.choice(len(sample), 3, replace=False)]
        normal = np.cross(b - a, c - a)
        length = np.linalg.norm(normal)
        if length < 0.05:   # nearly in line
            continue
        normal *= np.sign(normal @ up) / length
        if normal @ up < np.cos(np.radians(max_tilt_deg)):
            continue
        if abs(-(normal @ a) - height) > max_height_error_m:
            continue
        count = np.count_nonzero(np.abs((sample - a) @ normal) < inlier_m)
        if count > best_count:
            best, best_count = (normal, normal @ a), count
    if best is None:
        raise LevelingError('no plane near the floor the URDF mount expects')

    normal, offset = best
    for _ in range(5):
        floor = points[np.abs(points @ normal - offset) < inlier_m]
        if len(floor) < min_inliers:
            raise LevelingError(f'only {len(floor)} points on the best floor plane')
        centre = floor.mean(axis=0)
        _, sizes, axes = np.linalg.svd(floor - centre, full_matrices=False)
        normal = axes[2] * np.sign(axes[2] @ up)
        offset = normal @ centre
    if sizes[1] / np.sqrt(len(floor)) < min_spread_m:
        raise LevelingError('the floor seen is too narrow a strip to give its tilt')
    if normal @ up < np.cos(np.radians(max_tilt_deg)) or abs(-offset - height) > max_height_error_m:
        raise LevelingError('the floor found is too far from the URDF mount')
    return normal, -offset


def angle_deg(a, b):
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    cosine = a @ b / (np.linalg.norm(a) * np.linalg.norm(b))
    return float(np.degrees(np.arccos(np.clip(cosine, -1.0, 1.0))))


def accel_offset(mean_accel, floor_normal, max_error_deg=20.0):
    """What to subtract from every reading. A parked accelerometer reads
    gravity's reaction: GRAVITY, straight up. Raises LevelingError when the
    error is beyond what has been seen: a wrong mount or a broken IMU."""
    error = angle_deg(mean_accel, floor_normal)
    if error > max_error_deg:
        raise LevelingError(f'the IMU is {error:.1f} deg from the floor (limit {max_error_deg:g}): '
                            'check the L2 mount in the URDF, or the IMU')
    return np.asarray(mean_accel, dtype=float) - GRAVITY * np.asarray(floor_normal, dtype=float)


class RawImu:
    """A sensor_msgs/Imu as it came off the wire (little-endian CDR)."""

    # After the header: orientation 4, its covariance 9, angular velocity 3,
    # its covariance 9, linear acceleration 3, its covariance 9 doubles.
    _GYRO, _ACCEL, _DOUBLES = 13 * 8, 25 * 8, 37

    def __init__(self, data):
        if data[1] != 1:
            raise ValueError('not little-endian CDR')
        self.data = bytearray(data)
        # 4 bytes of encapsulation, then: sec, nanosec, frame_id length, frame_id.
        sec, nanosec, length = struct.unpack_from('<iII', self.data, 4)
        self.stamp_s = sec + nanosec * 1e-9
        self._body = 4 + (12 + length + 7) // 8 * 8   # doubles align to 8 after the encapsulation
        if len(self.data) < self._body + self._DOUBLES * 8:
            raise ValueError('too short for a sensor_msgs/Imu')

    @property
    def gyro(self):
        return struct.unpack_from('<3d', self.data, self._body + self._GYRO)

    @property
    def accel(self):
        return struct.unpack_from('<3d', self.data, self._body + self._ACCEL)

    def without(self, offset):
        """The message's bytes with offset taken from the linear acceleration."""
        x, y, z = self.accel
        struct.pack_into('<3d', self.data, self._body + self._ACCEL,
                         x - offset[0], y - offset[1], z - offset[2])
        return bytes(self.data)
