"""Writes simulated RC-ros2 bags with a known room, path and camera pose, for
checking the whole chain. analysis/test.sh runs it.

The L2 hangs where this checkout's URDF puts it, its IMU's accelerometer is off
by about 9 deg, it reads too far as the real one does, and the car parks before it drives."""
import json
import pathlib
import sys

import cv2
import numpy as np
from builtin_interfaces.msg import Time
from mcap.writer import CompressionType, Writer
from rclpy.serialization import serialize_message
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, CompressedImage, Imu, PointCloud2, PointField

from rc_hardware_control import l2_range
from rc_hardware_control.urdf_snapshot import snapshot
from rclab import geometry as g
from rclab import rig as rig_module

ROOM = np.array([[-4.0, -2.0, 0.0], [4.5, 6.0, 2.8]])
BOXES = np.array([[[1.0, 1.4, 0], [1.6, 2.1, 0.9]], [[-0.9, 1.2, 0], [-0.3, 2.6, 0.5]], [[3.2, 3.0, 0], [4.5, 4.2, 1.5]],
                  [[-4.0, 4.5, 0], [-2.6, 6.0, 1.1]], [[-3.6, -1.6, 0], [-2.9, -0.4, 0.7]], [[2.6, -2.0, 0], [3.4, -1.3, 1.9]]])
CAMERA_K, SIZE = (460.0, 460.0, 320.0, 240.0), (640, 480)
IMU_ERROR = np.array([1.1, -1.0, 0.1])
PARKED = 6.0
START = 1798460000


def cast(origins, directions):
    """(distance, colour RGB) of rays into the room."""
    with np.errstate(divide='ignore', invalid='ignore'):
        inverse = 1 / directions
        far = np.where(directions > 0, (ROOM[1] - origins) * inverse, (ROOM[0] - origins) * inverse)
        best = np.nanmin(far, axis=1)
        solid = np.zeros(len(best), int)
        for i, (low, high) in enumerate(BOXES, 1):
            a, b = (low - origins) * inverse, (high - origins) * inverse
            near, exit_ = np.nanmax(np.minimum(a, b), axis=1), np.nanmin(np.maximum(a, b), axis=1)
            hit = (near < exit_) & (near > 0) & (near < best)
            best[hit], solid[hit] = near[hit], i
    p = origins + directions * best[:, None]
    checks = np.floor(p / 0.25 + 1e-6).astype(int).sum(axis=1) % 2
    base = np.array([[150, 140, 120], [200, 60, 50], [50, 160, 70], [60, 80, 200], [210, 180, 40], [160, 60, 180], [40, 180, 190]])[solid]
    return best, base * (0.6 + 0.4 * checks[:, None])


def car(t, radius, sign):
    """(R, p) of base_footprint: parked, then one lap of a circle, then parked."""
    lap, ramp = 2 * np.pi * radius / 0.5, 2.0
    s = np.clip(np.asarray(t, float) - PARKED, 0, lap + ramp)
    d = np.where(s < ramp, s**2 / (2 * ramp), np.where(s < lap, s - ramp / 2, lap - (lap + ramp - s)**2 / (2 * ramp)))
    angle = sign * d * 0.5 / radius
    p = np.stack([radius * np.sin(np.abs(angle)), sign * radius * (1 - np.cos(angle)), 0 * angle], axis=-1)
    return Rotation.from_rotvec(np.stack([0 * angle, 0 * angle, angle], axis=-1)), p


def write(folder, rig, truth, radius=1.9, sign=1, seed=0):
    rng = np.random.default_rng(seed)
    folder.mkdir(parents=True)
    mount = g.lidar_mount(rig)
    imu_mount = mount @ np.linalg.inv(g.T_IMU_LIDAR)
    camera_mount = mount @ truth
    duration = PARKED + 2 * np.pi * radius / 0.5 + 2 + 2

    def sensor(t, m):
        r, p = car(t, radius, sign)
        return r.as_matrix() @ m[:3, :3], p + r.apply(m[:3, 3])

    def stamp(t):
        ns = START * 10**9 + round(t * 1e9)
        return ns, Time(sec=ns // 10**9, nanosec=ns % 10**9)

    out = []
    # 250 Hz IMU, from the path itself
    t = np.arange(0, duration, 0.004)
    h = 0.002
    (_, p0), (r1, p1), (_, p2) = sensor(t - h, imu_mount), sensor(t, imu_mount), sensor(t + h, imu_mount)
    force = (p2 - 2 * p1 + p0) / h**2 + [0, 0, 9.81]
    accel = np.einsum('nji,nj->ni', r1, force) + IMU_ERROR + rng.normal(0, 0.05, (len(t), 3))
    ra, rb = sensor(t - h, imu_mount)[0], sensor(t + h, imu_mount)[0]
    gyro = Rotation.from_matrix(np.einsum('nji,njk->nik', ra, rb)).as_rotvec() / (2 * h) + rng.normal(0, 0.002, (len(t), 3))
    for i, ti in enumerate(t):
        m = Imu()
        ns, m.header.stamp = stamp(ti)
        m.header.frame_id = 'unilidar_imu'
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = map(float, gyro[i])
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = map(float, accel[i])
        out.append((ns + 1_000_000, '/unilidar/imu', m))
    # 12 Hz cloud over the dome, each point from where the car was
    kind = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('pad', 'V4'), ('intensity', '<f4'), ('ring', '<u4'), ('time', '<f4'), ('end', 'V4')])
    for start in np.arange(0, duration - 0.1, 1 / 12):
        n = 4900
        dt = np.arange(n) / n / 12
        azimuth, elevation = 2 * np.pi * 216.3 * (start + dt), np.pi / 2 * np.abs(((start + dt) * 5.55 * 2.17) % 2 - 1)
        ray = np.stack([np.cos(elevation) * np.cos(azimuth), np.cos(elevation) * np.sin(azimuth), np.sin(elevation)], axis=1)
        r, p = sensor(start + dt, mount)
        distance, colour = cast(p, np.einsum('nij,nj->ni', r, ray))
        points = np.zeros(n, kind)
        xyz = ray * (distance + rng.normal(0, 0.008, n))[:, None]
        points['x'], points['y'], points['z'] = l2_range.correct(xyz, 1 / l2_range.DIVISOR).T   # its range error, put in
        points['intensity'], points['time'] = colour.mean(axis=1), dt
        m = PointCloud2(height=1, width=n, point_step=kind.itemsize, row_step=kind.itemsize * n, is_dense=True, data=points.tobytes())
        m.fields = [PointField(name=k, offset=kind.fields[k][1], datatype=6 if k == 'ring' else 7, count=1)
                    for k in ('x', 'y', 'z', 'intensity', 'ring', 'time')]
        _, m.header.stamp = stamp(start)
        m.header.frame_id = 'unilidar_lidar'
        out.append((stamp(start + 1 / 12)[0] + 2_000_000, '/unilidar/cloud', m))
    # 5 Hz colour, enough for this and quicker to draw than 15
    fx, fy, cx, cy = CAMERA_K
    u, v = np.meshgrid(np.arange(0, SIZE[0], 2) + 0.5, np.arange(0, SIZE[1], 2) + 0.5)
    ray = np.stack([(u - cx) / fx, (v - cy) / fy, np.ones_like(u)], axis=-1).reshape(-1, 3)
    ray /= np.linalg.norm(ray, axis=1)[:, None]
    for ti in np.arange(0, duration - 0.1, 0.2):
        r, p = sensor(ti, camera_mount)
        _, colour = cast(np.broadcast_to(p, ray.shape), ray @ r.T)
        image = cv2.resize(colour.reshape(*u.shape, 3).astype(np.uint8)[:, :, ::-1], SIZE)
        m = CompressedImage(format='rgb8; jpeg compressed bgr8', data=cv2.imencode('.jpg', image)[1].tobytes())
        ns, m.header.stamp = stamp(ti)
        info = CameraInfo(width=SIZE[0], height=SIZE[1], distortion_model='plumb_bob', d=[0.0] * 5,
                          k=[fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0])
        info.header.stamp = m.header.stamp
        m.header.frame_id = info.header.frame_id = 'camera_color_optical_frame'
        out += [(ns + 5_000_000, '/camera/color/image_raw/compressed', m), (ns + 5_000_001, '/camera/color/camera_info', info)]
    with (folder / f'{folder.name}_0.mcap').open('wb') as f:
        writer = Writer(f, use_chunking=False, compression=CompressionType.NONE)
        writer.start('ros2', 'simulate')
        channels = {}
        for ns, topic, m in sorted(out, key=lambda x: x[0]):
            if topic not in channels:
                name = f'sensor_msgs/msg/{type(m).__name__}'
                channels[topic] = writer.register_channel(topic, 'cdr', writer.register_schema(name, 'ros2msg', b'# simulated'))
            writer.add_message(channels[topic], ns, serialize_message(m), ns)
        writer.finish()
    (folder / 'metadata.yaml').write_text('simulated: true\n')


def main(root):
    commit = rig_module.resolve('HEAD')
    rig, _ = rig_module.at_commit(commit)
    root.mkdir(parents=True)
    # The camera a little off its tape measurements, as a real one would be
    truth = g.guess_camera(rig) @ g.transform(Rotation.from_euler('xyz', [6, 2, -1], degrees=True), [0.02, -0.01, 0.01])
    (root / 'truth.json').write_text(json.dumps({'results': {'T_lidar_camera': g.to_vector(truth)}}))
    for name, radius, sign, seed in (('session_sim_a', 1.9, 1, 0), ('session_sim_b', 1.5, 1, 1)):
        write(root / 'l2' / name, rig, truth, radius, sign, seed)
        if name.endswith('a'):   # as the car's recorder leaves it; the other names its commit
            (root / 'l2' / name / 'recorded.urdf').write_text(snapshot())
        (root / 'l2' / name / 'notes.yaml').write_text(
            f'what: simulated lap\n' + (f'rig: "{commit}"\n' if name.endswith('b') else '') + f'level_start: yes\nevents:\n- {{t: {PARKED}, note: starts driving}}\n')


if __name__ == '__main__':
    main(pathlib.Path(sys.argv[1]))
