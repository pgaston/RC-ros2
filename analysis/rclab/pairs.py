"""Image and metric depth pairs for training: L2 points gathered around each
picture's moment, moved to where the camera was, and projected into it.

pairs/images/<stamp>.jpg  the picture, undistorted
pairs/depth/<stamp>.png   16-bit, the same size: distance along the camera's
                          axis in millimetres; 0 = no measurement
"""
import csv
import json
from collections import deque

import numpy as np
from scipy.spatial.transform import Rotation

from . import bag as b
from . import db
from . import geometry as g
from .cloud import camera_model, images, need_odometry, project, visible

COLUMNS = ['stamp_ns', 't', 'image', 'depth', 'n_points', 'coverage', 'median_depth_m', 'speed_mps', 'turn_dps']


def depth_image(points, odom_camera, k, shape, max_depth):
    camera = g.apply(np.linalg.inv(odom_camera), points)
    camera = camera[(camera[:, 2] > 0.2) & (camera[:, 2] < max_depth)]
    u, v = project(camera, k)
    inside = (u >= 0) & (v >= 0) & (u < shape[1]) & (v < shape[0])
    u, v, z = u[inside], v[inside], camera[inside, 2]
    ok = visible(u, v, z, shape)
    u, v, z = u[ok].astype(int), v[ok].astype(int), z[ok]
    depth = np.full(shape, np.inf)
    np.minimum.at(depth, (v, u), z)
    return np.where(np.isfinite(depth), np.round(depth * 1000), 0).astype(np.uint16)


def overlay(image, depth, max_depth):
    """The picture with its depth points drawn on it, red near to blue far."""
    import cv2
    v, u = np.nonzero(depth)
    z = depth[v, u] / 1000
    level = 255 * (1 - np.log(np.clip(z, 0.5, max_depth) / 0.5) / np.log(max_depth / 0.5))
    colours = cv2.applyColorMap(level.astype(np.uint8)[:, None], cv2.COLORMAP_TURBO)[:, 0]
    out = (image * 0.6).astype(np.uint8)
    for x, y, c in zip(u, v, colours.tolist()):
        cv2.circle(out, (int(x), int(y)), 2, c, -1)
    return out


def run(root, bag, window, every_m, every_deg, max_turn, max_depth, allow_guess):
    import cv2
    folder = root / bag
    odom, trajectory = need_odometry(root, bag)
    _, _, known = db.bag_info(root, bag)
    calibration, record = g.load_calibration(root, known['id'])
    if calibration is None:
        raise SystemExit(f"No camera calibration for {known['id']}: see 'Calibrate the camera' in analysis/README.md")
    if record['source'] == 'guess' and not allow_guess:
        raise SystemExit(f"{known['id']} has only the URDF's tape-measured camera pose. A degree off "
                         'puts wrong depths on every edge, so it is not used for training data.\n'
                         'Calibrate it, or add --allow-guess to look at the result anyway.')
    k, shape, undistort = camera_model(folder)
    imu_camera = g.T_IMU_LIDAR @ calibration

    # Choose the pictures: spread out by movement, and not while turning fast (blur, and
    # any camera-lidar clock error shows most then).
    chosen, last = [], None
    first = None
    for stamp, _ in images(folder):
        first = stamp if first is None else first
        if not (trajectory.covers(stamp - int(1e8)) and trajectory.covers(stamp + int(1e8))):
            continue
        pose = trajectory.pose(stamp) @ imu_camera
        r, p = trajectory.at(trajectory.seconds([stamp - int(1e8), stamp + int(1e8)]))
        speed = np.linalg.norm(p[1] - p[0]) / 0.2
        turn = np.degrees(Rotation.from_matrix(r[0].T @ r[1]).magnitude()) / 0.2
        if turn > max_turn:
            continue
        if last is not None and np.linalg.norm(pose[:3, 3] - last[:3, 3]) < every_m and \
                np.degrees(Rotation.from_matrix(last[:3, :3].T @ pose[:3, :3]).magnitude()) < every_deg:
            continue
        last = pose
        chosen.append((stamp, pose, speed, turn))
    if not chosen:
        raise SystemExit('no usable pictures: none is inside the odometry, or the car turns throughout')

    out = db.derived(root, bag, 'pairs')
    for name in ('images', 'depth', 'overlay'):
        (out / name).mkdir(parents=True, exist_ok=True)
        for old in (out / name).iterdir():
            old.unlink()
    clouds = (b.decode_cloud(data) for _, _, _, data in b.messages(folder, (b.CLOUD,), errors=[]))
    held, upcoming = deque(), next(clouds, None)
    wanted = {c[0]: c for c in chosen}
    rows, half = [], int(window * 1e9)
    for stamp, decode in images(folder):
        if stamp not in wanted:
            continue
        _, pose, speed, turn = wanted.pop(stamp)
        while upcoming is not None and upcoming['stamp'] <= stamp + half:
            if trajectory.covers(upcoming['stamp']):
                far = np.linalg.norm(upcoming['xyz'], axis=1) > 0.5
                cloud = {**upcoming, 'xyz': upcoming['xyz'][far], 'time': upcoming['time'][far]}
                if far.any():
                    held.append((upcoming['stamp'], trajectory.deskew(cloud)))
            upcoming = next(clouds, None)
        while held and held[0][0] < stamp - half:
            held.popleft()
        if not held:
            continue
        depth = depth_image(np.concatenate([p for _, p in held]), pose, k, shape, max_depth)
        n = int(np.count_nonzero(depth))
        if n < 200:
            continue
        image = undistort(decode())
        cv2.imwrite(str(out / 'images' / f'{stamp}.jpg'), image, [cv2.IMWRITE_JPEG_QUALITY, 95])
        cv2.imwrite(str(out / 'depth' / f'{stamp}.png'), depth)
        if len(rows) % 10 == 0:
            cv2.imwrite(str(out / 'overlay' / f'{stamp}.jpg'), overlay(image, depth, max_depth))
        rows.append({'stamp_ns': stamp, 't': round((stamp - first) / 1e9, 2),
                     'image': f'images/{stamp}.jpg', 'depth': f'depth/{stamp}.png', 'n_points': n,
                     'coverage': round(n / depth.size, 5),
                     'median_depth_m': round(float(np.median(depth[depth > 0])) / 1000, 2),
                     'speed_mps': round(float(speed), 2), 'turn_dps': round(float(turn), 1)})
    with (out / 'frames.csv').open('w', newline='') as f:
        writer = csv.DictWriter(f, COLUMNS)
        writer.writeheader()
        writer.writerows(rows)
    if not rows:
        raise SystemExit('no picture had 200 lidar points in it: check the calibration')
    summary = {'pairs': len(rows), 'size': [shape[1], shape[0]], 'fx_fy_cx_cy': [float(v) for v in k],
               'median_points': int(np.median([r['n_points'] for r in rows])), 'window_s': window,
               'max_depth_m': max_depth, 'calibration': record['source']}
    db.write_manifest(root, bag, 'pairs', summary, {
        **db.rig_inputs(root, known), 'odom_created': odom['created']})
    print(f'  {json.dumps(summary)}\n  look through {out}/overlay before training on these')
