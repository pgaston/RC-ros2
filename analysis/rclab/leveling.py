"""The L2 IMU's error at this bag's power-up, from the floor: the car's own
imu_leveling.py, given the still window this finds in a bag."""
import numpy as np
from rc_hardware_control.imu_leveling import (LevelingError, accel_offset, angle_deg, fit_floor,
                                              is_still)

from . import bag as b

WINDOW_S = 3.0


def level(folder, mount, search_s):
    """{'offset', 'normal', 'height', 'at_s', ...} from the first still stretch of
    the bag with the floor in view. Raises LevelingError if there is none."""
    imu, clouds, first = [], [], None
    for topic, _, _, data in b.messages(folder, (b.IMU, b.CLOUD), errors=[]):
        if topic == b.IMU:
            stamp, gyro, accel = b.decode_imu(data)
            first = stamp if first is None else first
            imu.append((stamp, *gyro, *accel))
        else:
            cloud = b.decode_cloud(data)
            stamp = cloud['stamp']
            clouds.append((stamp, cloud['xyz']))
        if first is not None and stamp - first > search_s * 1e9:
            break
    if not imu or not clouds:
        raise LevelingError('no IMU or no cloud at the start of the bag')
    stamps = np.array([m[0] for m in imu])
    values = np.array([m[1:] for m in imu])
    reason = 'the car is never still'
    for start in np.arange(stamps[0], stamps[-1] - WINDOW_S * 1e9 + 1, 0.5e9):
        inside = (stamps >= start) & (stamps < start + WINDOW_S * 1e9)
        gyro, accel = values[inside, :3], values[inside, 3:]
        if inside.sum() < 100 * WINDOW_S or not is_still(accel, gyro):
            continue
        points = [p for t, p in clouds if start <= t < start + WINDOW_S * 1e9]
        if len(points) < 5 * WINDOW_S:
            reason = 'the cloud has gaps where the car is still'
            continue
        up = mount[2, :3]
        try:
            normal, height = fit_floor(np.concatenate(points), up, mount[2, 3])
            offset = accel_offset(accel.mean(axis=0), normal)
        except LevelingError as e:
            reason = str(e)
            continue
        return {'offset': [float(v) for v in offset], 'normal': [float(v) for v in normal],
                'height_m': round(float(height), 4), 'at_s': round((start - stamps[0]) / 1e9, 1),
                'imu_error_deg': round(angle_deg(accel.mean(axis=0), normal), 2),
                'floor_vs_rig_deg': round(angle_deg(normal, up), 2)}
    raise LevelingError(reason)
