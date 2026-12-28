"""auto.yaml and notes.yaml beside each bag."""
import datetime as dt
import math
import statistics
import struct

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from . import bag as b

STAMPED = ('/PointCloud2', '/Imu', '/Image', '/CompressedImage', '/CameraInfo')
EXPECTED_HZ = {b.CLOUD: 12, b.IMU: 250, b.IMAGES[0]: 15, b.IMAGES[1]: 15}

NOTES = """\
# Yours to edit; the lab never overwrites this file.
what: ""            # one line: what this bag is
kind: ""            # drive | parked | handheld | calibration | test
place: ""           # e.g. barn, patio, living room
surface: ""         # e.g. concrete, grass, rug
conditions: ""      # light, weather, people or things moving
rig: ""             # leave empty to use the URDF recorded with the bag; "lab rig BAG REF" sets another; none = not on the car
l2_power_cycle: ""  # yes | no: L2 power-cycled since the previous bag?
level_start: ""     # yes | no: parked still on level floor at the start?
loop_closed: ""     # yes | no: ended where it started?
code: ""            # git branch and commit the Jetson was running
quality: ""         # good | usable | discard
events: []          # e.g. - {t: 42, note: "person walks past"}   (t = seconds from start)
remarks: ""
"""


def inspect(folder):
    topics, transforms, camera, image, warnings = {}, {}, None, None, []
    gyro, accel, imu_start, first, last = [], [], None, None, None
    for topic, kind, t, data in b.messages(folder, errors=warnings):
        first = t if first is None else min(first, t)
        last = t if last is None else max(last, t)
        s = topics.setdefault(topic, {'type': kind, 'n': 0, 'bytes': 0, 'first': t, 'last': t,
                                      'gap': 0, 'gap_at': t, 'lags': []})
        if t - s['last'] > s['gap']:
            s['gap'], s['gap_at'] = t - s['last'], s['last']
        s['n'] += 1
        s['bytes'] += len(data)
        s['last'] = t
        if kind.endswith(STAMPED):   # header.stamp comes first
            sec, nsec = struct.unpack_from(('<' if data[1] & 1 else '>') + 'iI', data, 4)
            s['lags'].append((t - sec * 10**9 - nsec) / 1e6)
        if topic == '/tf_static':
            for parent, child, xyz, q in b.decode_transforms(data):
                transforms[f'{parent} -> {child}'] = {
                    'xyz_m': [round(v, 4) for v in xyz],
                    'rpy_deg': [round(float(v), 2) for v in Rotation.from_quat(q).as_euler('xyz', degrees=True)]}
        elif kind.endswith('/CameraInfo') and camera is None:
            camera = b.decode_camera_info(data)
        elif kind.endswith('/CompressedImage') and image is None:
            c = b.Cdr(data)
            c.header()
            image = c.string()
        elif kind.endswith('/Image') and image is None:
            c = b.Cdr(data)
            c.header(), c.get('I', 2)
            image = c.string()
        elif topic == b.IMU:
            imu_start = t if imu_start is None else imu_start
            if t - imu_start <= 10e9:
                _, w, a = b.decode_imu(data)
                gyro.append(math.hypot(*w))
                accel.append(a)
    if not (folder / 'metadata.yaml').exists():
        warnings.append('no metadata.yaml: "ros2 bag reindex" it before playing it')
    if first is None:
        return {'warnings': warnings + ['no messages']}

    described = {}
    for name, s in sorted(topics.items()):
        span = (s['last'] - s['first']) / 1e9
        entry = {'type': s['type'], 'count': s['n'], 'mb': round(s['bytes'] / 1e6, 1)}
        if s['n'] > 1 and span > 0:
            hz = (s['n'] - 1) / span
            entry.update(hz=round(hz, 1), longest_gap_s=round(s['gap'] / 1e9, 2),
                         gap_at_s=round((s['gap_at'] - first) / 1e9, 1))
            expected = EXPECTED_HZ.get(name)
            if expected and hz < 0.8 * expected:
                warnings.append(f'{name}: {hz:.1f} Hz, expected about {expected}')
            if expected and s['gap'] / 1e9 > max(0.5, 5 / expected):
                warnings.append(f"{name}: {s['gap'] / 1e9:.1f} s gap at {entry['gap_at_s']} s")
        if name in EXPECTED_HZ:
            late, early = (s['first'] - first) / 1e9, (last - s['last']) / 1e9
            if late > 1:
                warnings.append(f'{name}: starts {late:.1f} s into the bag')
            if early > 1:
                warnings.append(f'{name}: stops {early:.1f} s before the end')
        if s['lags']:
            lag = statistics.median(s['lags'])
            entry['stamp_to_record_ms'] = round(lag, 1)
            if not -50 < lag < 500:
                warnings.append(f'{name}: stamps are {lag:.0f} ms from record time; check the clock')
        described[name] = entry
    warnings += [f'{n}: not in the bag' for n in (b.CLOUD, b.IMU) if n not in topics]

    start = dt.datetime.fromtimestamp(first / 1e9, dt.timezone.utc)
    result = {'start_local': start.astimezone().isoformat(timespec='seconds'),
              'start_utc': start.isoformat(timespec='seconds'),
              'duration_s': round((last - first) / 1e9, 1),
              'size_mb': round(sum(f.stat().st_size for f in folder.glob('*.mcap')) / 1e6, 1),
              'warnings': warnings, 'topics': described,
              'camera': camera and {**camera, 'image_format': image},
              'tf_static_as_recorded': transforms}
    if gyro:
        result['imu_first_10s'] = {'median_gyro_rad_s': round(statistics.median(gyro), 4),
                                   'mean_accel': [round(float(v), 3) for v in np.mean(accel, axis=0)]}
    return result


def bag_folders(root):
    made = {'derived', 'models', 'calibration'}   # at the top only: l2/calibration holds bags
    return sorted({p.parent for p in root.rglob('*.mcap')
                   if p.relative_to(root).parts[0] not in made})


def describe_all(root, force=False):
    for folder in bag_folders(root):
        auto, notes = folder / 'auto.yaml', folder / 'notes.yaml'
        newest = max(p.stat().st_mtime for p in folder.glob('*.mcap'))
        size = round(sum(f.stat().st_size for f in folder.glob('*.mcap')) / 1e6, 1)
        old = yaml.safe_load(auto.read_text()) if auto.exists() and not force else None
        if not old or auto.stat().st_mtime < newest or old.get('size_mb', size) != size:
            print(f'reading {folder.relative_to(root)}', flush=True)
            auto.write_text('# Written by the lab from the bag; edits are lost.\n'
                            + yaml.safe_dump(inspect(folder), sort_keys=False, width=100))
        if not notes.exists():
            notes.write_text(NOTES)
