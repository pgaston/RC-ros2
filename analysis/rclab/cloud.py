"""One 3D cloud of a whole drive, coloured from the camera when it is calibrated."""
import json

import numpy as np

from . import bag as b
from . import db
from . import geometry as g


def write_ply(path, xyz, rgb, intensity):
    points = np.empty(len(xyz), np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('red', 'u1'),
                                          ('green', 'u1'), ('blue', 'u1'), ('intensity', '<f4')]))
    points['x'], points['y'], points['z'] = np.asarray(xyz, np.float32).T
    points['red'], points['green'], points['blue'] = np.asarray(rgb, np.uint8).T
    points['intensity'] = intensity
    names = ''.join(f'property {"uchar" if n in ("red", "green", "blue") else "float"} {n}\n'
                    for n in points.dtype.names)
    with open(path, 'wb') as f:
        f.write(f'ply\nformat binary_little_endian 1.0\nelement vertex {len(xyz)}\n{names}end_header\n'.encode())
        f.write(points.tobytes())


def read_ply(path):
    """(xyz, rgb) of a file written by write_ply."""
    with open(path, 'rb') as f:
        n = 0
        while (line := f.readline()) != b'end_header\n':
            if line.startswith(b'element vertex'):
                n = int(line.split()[-1])
        p = np.frombuffer(f.read(), np.dtype([('xyz', '<f4', 3), ('rgb', 'u1', 3), ('i', '<f4')]), n)
    return p['xyz'], p['rgb']


class Voxels:
    """Running means of points in cells, merged in batches."""

    def __init__(self, size):
        self.size, self.batch, self.held = size, [], 0
        self.keys, self.sums = np.empty((0, 3), np.int32), np.empty((0, 5))

    def add(self, xyz, intensity):
        self.batch.append(np.column_stack([xyz, intensity, np.ones(len(xyz))]))
        self.held += len(xyz)
        if self.held > 2_000_000:
            self.merge()

    def merge(self):
        if not self.batch:
            return
        rows = np.concatenate(self.batch)
        keys = np.concatenate([self.keys, np.floor(rows[:, :3] / self.size).astype(np.int32)])
        rows = np.concatenate([self.sums, rows])
        self.keys, index = np.unique(keys, axis=0, return_inverse=True)
        index = index.ravel()
        self.sums = np.stack([np.bincount(index, rows[:, i], len(self.keys)) for i in range(5)], axis=1)
        self.batch, self.held = [], 0

    def result(self, min_points):
        self.merge()
        s = self.sums[self.sums[:, 4] >= min_points]
        return s[:, :3] / s[:, 4:5], s[:, 3] / s[:, 4]


def height_colours(z):
    low, high = np.percentile(z, [2, 98])
    h = np.clip((z - low) / max(high - low, 1e-6), 0, 1)
    import cv2
    return cv2.applyColorMap((h * 255).astype(np.uint8)[:, None], cv2.COLORMAP_VIRIDIS)[:, 0, ::-1]


def project(xyz_camera, k):
    """(u, v) of points in front of a pinhole camera."""
    fx, fy, cx, cy = k
    return (fx * xyz_camera[:, 0] / xyz_camera[:, 2] + cx,
            fy * xyz_camera[:, 1] / xyz_camera[:, 2] + cy)


def visible(u, v, z, shape, cell=4, relative=0.08, margin=0.10):
    """Which points are not behind nearer ones. Compares each point with the
    nearest in its small image cell and those left and right of it: not those
    above and below, or the floor would hide itself."""
    h, w = shape[0] // cell + 1, shape[1] // cell + 1
    cu, cv = (u / cell).astype(int), (v / cell).astype(int)
    nearest = np.full((h, w + 2), np.inf)
    np.minimum.at(nearest, (cv, cu + 1), z)
    nearest[:, 1:-1] = np.minimum(np.minimum(nearest[:, :-2], nearest[:, 1:-1]), nearest[:, 2:])
    return z <= nearest[cv, cu + 1] * (1 + relative) + margin


def camera_model(folder):
    """((fx, fy, cx, cy), (h, w), undistort(image)) from the bag's camera_info."""
    import cv2
    for _, _, _, data in b.messages(folder, (b.CAMERA_INFO,), errors=[]):
        info = b.decode_camera_info(data)
        break
    else:
        raise SystemExit(f'{folder} has no {b.CAMERA_INFO}: was the camera recorded?')
    k, d = np.array(info['k']).reshape(3, 3), np.array(info['d'])
    if k[0, 0] <= 0:   # what a driver publishes for a camera nobody has calibrated
        raise SystemExit(f'{folder}: camera_info is empty, so the lens is not calibrated. A RealSense brings its own '
                         'calibration; other cameras need one made with a checkerboard (camera_calibration).')
    if np.any(np.abs(d) > 1e-9):
        size = (info['width'], info['height'])
        if info['model'] in ('plumb_bob', 'rational_polynomial'):
            maps = cv2.initUndistortRectifyMap(k, d, None, k, size, cv2.CV_16SC2)
        elif info['model'] in ('equidistant', 'fisheye'):   # wide lenses
            maps = cv2.fisheye.initUndistortRectifyMap(k, d[:4], np.eye(3), k, size, cv2.CV_16SC2)
        else:
            raise SystemExit(f"lens model {info['model']} with non-zero coefficients is not supported")

        def undistort(image):
            return cv2.remap(image, *maps, cv2.INTER_LINEAR)
    else:
        def undistort(image):
            return image
    return (k[0, 0], k[1, 1], k[0, 2], k[1, 2]), (info['height'], info['width']), undistort


def images(folder):
    """(stamp, BGR image) of the bag's colour stream. Decoding is left to the caller."""
    for topic, _, _, data in b.messages(folder, b.IMAGES, errors=[]):
        c = b.Cdr(data)
        stamp, _ = c.header()
        yield stamp, (lambda data=data, topic=topic: b.decode_image(data, topic.endswith('compressed'))[1])


def need_odometry(root, bag):
    manifest = db.read_manifest(root, bag, 'odom')
    if not manifest:
        raise SystemExit(f'{bag} has no odometry yet: run "lab odom {bag}" first')
    return manifest, g.Trajectory(db.derived(root, bag, 'odom') / 'trajectory.csv')


def colourise(folder, xyz, trajectory, lidar_camera, max_range, every_m=0.25):
    """Mean colour of each point over the images that see it, nearer views
    weighing more. Returns (rgb, seen)."""
    k, shape, undistort = camera_model(folder)
    total, weight = np.zeros((len(xyz), 3)), np.zeros(len(xyz))
    last, used = None, 0
    imu_camera = g.T_IMU_LIDAR @ lidar_camera
    for stamp, decode in images(folder):
        if not trajectory.covers(stamp):
            continue
        pose = trajectory.pose(stamp) @ imu_camera
        if last is not None and np.linalg.norm(pose[:3, 3] - last[:3, 3]) < every_m and \
                np.trace(last[:3, :3].T @ pose[:3, :3]) > 1 + 2 * np.cos(np.radians(5)):
            continue
        last = pose
        near = np.flatnonzero(np.linalg.norm(xyz - pose[:3, 3], axis=1) < max_range)
        camera = g.apply(np.linalg.inv(pose), xyz[near])
        front = camera[:, 2] > 0.2
        near, camera = near[front], camera[front]
        u, v = project(camera, k)
        inside = (u >= 0) & (v >= 0) & (u < shape[1] - 1) & (v < shape[0] - 1)
        near, u, v, z = near[inside], u[inside], v[inside], camera[inside, 2]
        if not len(near):
            continue
        ok = visible(u, v, z, shape)
        near, u, v, z = near[ok], u[ok], v[ok], z[ok]
        image = undistort(decode())
        w = 1 / z**2
        total[near] += image[v.round().astype(int), u.round().astype(int), ::-1] * w[:, None]
        weight[near] += w
        used += 1
    seen = weight > 0
    rgb = np.zeros((len(xyz), 3))
    rgb[seen] = total[seen] / weight[seen, None]
    return rgb, seen, used


def run(root, bag, voxel, max_range, min_points):
    folder = root / bag
    odom, trajectory = need_odometry(root, bag)
    _, _, known = db.bag_info(root, bag)
    voxels = Voxels(voxel)
    for _, _, _, data in b.messages(folder, (b.CLOUD,), errors=[]):
        cloud = b.decode_cloud(data)
        if not trajectory.covers(cloud['stamp']):
            continue
        distance = np.linalg.norm(cloud['xyz'], axis=1)
        ok = (distance > 0.5) & (distance < max_range)
        cloud = {**cloud, **{n: cloud[n][ok] for n in ('xyz', 'intensity', 'time')}}
        if ok.any():
            voxels.add(trajectory.deskew(cloud), cloud['intensity'])
    xyz, intensity = voxels.result(min_points)
    if not len(xyz):
        raise SystemExit('no points left: try --min-points 1')
    rgb = height_colours(xyz[:, 2])
    out = db.derived(root, bag, 'map')
    out.mkdir(parents=True, exist_ok=True)
    write_ply(out / 'cloud.ply', xyz, rgb, intensity)
    summary = {'points': len(xyz), 'voxel_m': voxel, 'max_range_m': max_range}
    calibration, record = g.load_calibration(root, known['id'])
    (out / 'cloud_colour.ply').unlink(missing_ok=True)
    if calibration is None:
        print(f"  coloured by height only: no camera calibration for {known['id']}")
    elif not any(True for _ in images(folder)):
        print('  coloured by height only: no camera images in the bag')
    else:
        colour, seen, used = colourise(folder, xyz, trajectory, calibration, max_range)
        write_ply(out / 'cloud_colour.ply', xyz[seen], colour[seen], intensity[seen])
        summary.update(coloured_points=int(seen.sum()), images_used=used, calibration=record['source'])
        if record['source'] == 'guess':
            print('  WARNING colours use the tape-measure guess of the camera pose, not a calibration')
    db.write_manifest(root, bag, 'map', summary, {
        **db.rig_inputs(root, known), 'odom_created': odom['created']})
    print(f'  {json.dumps(summary)}\n  {out}')
