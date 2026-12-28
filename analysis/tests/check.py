"""Scores the lab's results on tests/simulate.py's bags against the truth."""
import csv
import json
import pathlib
import sqlite3
import sys

import cv2
import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).parent))
import simulate as s  # noqa: E402
from rc_hardware_control import l2_range  # noqa: E402
from rclab import bag as b, db, geometry as g, rig as rig_module  # noqa: E402
from rclab.cloud import read_ply  # noqa: E402

root = pathlib.Path(sys.argv[1])
truth = g.from_vector(json.loads((root / 'truth.json').read_text())['results']['T_lidar_camera'])
rig = rig_module.at_commit(rig_module.resolve('HEAD'))[0]
failed = []


def check(what, value, limit):
    ok = value <= limit
    print(f'{"ok  " if ok else "FAIL"} {what}: {value:.4f} (limit {limit})')
    if not ok:
        failed.append(what)


def to_surface(p):
    """Distance of points from the nearest wall or box face."""
    room = np.minimum(np.abs(p - s.ROOM[0]), np.abs(p - s.ROOM[1])).min(axis=1)
    for low, high in s.BOXES:
        q = np.maximum(low - p, p - high)
        outside = np.linalg.norm(np.maximum(q, 0), axis=1)
        room = np.minimum(room, np.where(q.max(axis=1) > 0, outside, -q.max(axis=1)))
    return room


for bag, radius in (('l2/session_sim_a', 1.9), ('l2/session_sim_b', 1.5)):
    print(bag)
    t = g.Trajectory(db.derived(root, bag, 'odom') / 'trajectory.csv')
    base_imu = g.lidar_mount(rig) @ np.linalg.inv(g.T_IMU_LIDAR)
    r, p = s.car((t.ns - s.START * 10**9) / 1e9, radius, 1)
    expected = p + r.apply(base_imu[:3, 3])
    check('path error, worst (m)', np.linalg.norm(t.xyz - expected, axis=1).max(), 0.10)
    turn = t.rotations.inv() * (r * s.Rotation.from_matrix(base_imu[:3, :3]))
    check('heading and tilt error, worst (deg)', np.degrees(turn.magnitude()).max(), 1.5)
    xyz, _ = read_ply(db.derived(root, bag, 'map') / 'cloud.ply')
    check('map points off the true surfaces, 90th percentile (m)', np.percentile(to_surface(xyz), 90), 0.06)
    cxyz, crgb = read_ply(db.derived(root, bag, 'map') / 'cloud_colour.ply')
    front = (np.abs(cxyz[:, 0] - 1.0) < 0.04) & (cxyz[:, 1] > 1.5) & (cxyz[:, 1] < 2.0) & (cxyz[:, 2] > 0.1) & (cxyz[:, 2] < 0.8)
    if front.sum() > 30:   # the red box
        red = crgb[front].astype(float)
        check('red box face not coloured red (share)', np.mean(red[:, 0] < 1.8 * red[:, 1]), 0.10)
    errors, bias = [], []
    for row in csv.DictReader((db.derived(root, bag, 'pairs') / 'frames.csv').open()):
        depth = cv2.imread(str(db.derived(root, bag, 'pairs') / row['depth']), cv2.IMREAD_UNCHANGED)
        v, u = np.nonzero(depth)
        fx, fy, cx, cy = s.CAMERA_K
        ray = np.stack([(u + 0.5 - cx) / fx, (v + 0.5 - cy) / fy, np.ones(len(u))], axis=1)
        r, p = s.car((int(row['stamp_ns']) - s.START * 10**9) / 1e9, radius, 1)
        pose = g.transform(r, p) @ g.lidar_mount(rig) @ truth
        true, _ = s.cast(np.broadcast_to(pose[:3, 3], ray.shape), ray @ pose[:3, :3].T)
        z = depth[v, u] / 1000
        errors.append(np.abs(z - true) / true)
        bias.append(np.median((z - true) / true))
    e = np.concatenate(errors)
    print(f'     {len(errors)} pairs, {len(e) // len(errors)} labels each')
    check('label error, median (share of distance)', np.median(e), 0.02)
    check('label scale bias (share)', abs(np.median(bias)), 0.01)
    check('labels over 10% wrong (share)', np.mean(e > 0.1), 0.06)
print('calibration/corrected_bags')
# decode_cloud corrects what it reads, so on a copy it corrects twice; undo one
copied, = (root / 'calibration/corrected_bags/session_sim_a').glob('*.db3')
copies = sqlite3.connect(copied).execute('SELECT m.data FROM messages m JOIN topics t ON t.id = m.topic_id '
                                         'WHERE t.name = ? ORDER BY m.timestamp', (b.CLOUD,))
pairs = [(b.decode_cloud(data)['xyz'], b.decode_cloud(copy)['xyz']) for (_, _, _, data), (copy,)
         in zip(b.messages(root / 'l2/session_sim_a', {b.CLOUD}), copies, strict=True)]
check('corrected copy differs from the lab\'s own correction, worst (m)',
      max(np.abs(l2_range.correct(copy, 1 / l2_range.DIVISOR) - own).max() for own, copy in pairs), 1e-5)
print('FAILED: ' + ', '.join(failed) if failed else 'all checks passed')
sys.exit(bool(failed))
