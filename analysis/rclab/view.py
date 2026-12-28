"""A drive in the Rerun viewer: the map, the path, and the camera with its depth
points where it was, on one time slider."""
import csv

import numpy as np

from . import db
from . import geometry as g
from .cloud import need_odometry, read_ply


def run(root, bag, save):
    import cv2
    import rerun as rr
    _, trajectory = need_odometry(root, bag)
    maps = db.derived(root, bag, 'map')
    rr.init('rccar-lab ' + bag.replace('/', ' '), spawn=save is None)
    if save:
        rr.save(save)
    rr.log('world', rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
    for name in ('cloud_colour.ply', 'cloud.ply'):
        if (maps / name).exists():
            xyz, rgb = read_ply(maps / name)
            rr.log('world/map', rr.Points3D(xyz, colors=rgb, radii=0.015), static=True)
            break
    else:
        print(f'no map yet: "lab map {bag}" makes one')
    rr.log('world/path', rr.LineStrips3D([trajectory.xyz], colors=[255, 80, 0], radii=0.02), static=True)
    for ns, p in zip(trajectory.ns, trajectory.xyz):
        rr.set_time('time', timestamp=np.datetime64(int(ns), 'ns'))
        rr.log('world/l2', rr.Points3D([p], colors=[255, 80, 0], radii=0.08))
    manifest = db.read_manifest(root, bag, 'pairs')
    if not manifest:
        return
    calibration = manifest['inputs']['calibration']['T_lidar_camera']
    fx, fy, cx, cy = manifest['summary']['fx_fy_cx_cy']
    w, h = manifest['summary']['size']
    folder = db.derived(root, bag, 'pairs')
    with (folder / 'frames.csv').open(newline='') as f:
        rows = list(csv.DictReader(f))
    for row in rows:
        pose = trajectory.pose(int(row['stamp_ns'])) @ g.T_IMU_LIDAR @ g.from_vector(calibration)
        rr.set_time('time', timestamp=np.datetime64(int(row['stamp_ns']), 'ns'))
        rr.log('world/camera', rr.Transform3D(translation=pose[:3, 3], mat3x3=pose[:3, :3]))
        rr.log('world/camera/image', rr.Pinhole(focal_length=[fx, fy], principal_point=[cx, cy],
                                                width=w, height=h, image_plane_distance=0.5))
        rr.log('world/camera/image', rr.EncodedImage(path=folder / row['image']))
        depth = cv2.imread(str(folder / row['depth']), cv2.IMREAD_UNCHANGED)
        v, u = np.nonzero(depth)
        z = depth[v, u] / 1000
        rr.log('world/camera/depth', rr.Points3D(
            np.stack([(u - cx) / fx * z, (v - cy) / fy * z, z], axis=1), radii=0.012, colors=[0, 200, 255]))
