#!/usr/bin/env python3
"""Scores the camera's depth (camera_depth.py) against the L2 while the car is driven.

For each depth picture, the L2 points measured within window_s of it are moved to where
the camera was (TF: odom, from Point-LIO), projected into the picture, and compared pixel
by pixel. Points hidden from the camera are left out. Pictures taken while turning faster
than max_turn_dps are skipped, and a parked car adds one every 2 s, so that standing still
does not swamp the result.

The L2 sees little above its own height, so nothing here speaks for the top of the picture.

/depth_vs_l2/image/compressed shows the depth picture with the L2 points on it: green
within 25%, red where the camera reads too far (it would drive on), blue too near.
Ctrl-C prints the result; it and one row per picture go to
output_dir/<date-time>-<name>/ (~/.ros/depth_test, runs/depth_test on the host).

Parameters: fixed_frame (odom; base_footprint only with the car parked), base_frame,
window_s, max_turn_dps, max_depth, output_dir, name.
"""
import csv
import json
import math
import pathlib
import signal
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Duration, Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, PointCloud2
from sensor_msgs_py.point_cloud2 import dtype_from_fields
from tf2_ros import Buffer, TransformException, TransformListener

from rc_hardware_control.camera_depth import Scores, match
from rc_hardware_control.lio_odometry import pose_matrix

SLICES = 4         # of an 83 ms L2 message, each placed by its own pose
GIVE_UP_S = 3.0    # how long a picture waits for the odometry and points after it


def nanoseconds(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def apply(t, points):
    return points @ t[:3, :3].T + t[:3, 3]


class DepthVsL2(Node):
    def __init__(self):
        super().__init__('depth_vs_l2')
        self._fixed = self._parameter('fixed_frame', 'odom')
        self._base = self._parameter('base_frame', 'base_footprint')
        self._window = int(self._parameter('window_s', 0.4) * 1e9)
        self._max_turn = self._parameter('max_turn_dps', 20.0)
        self._max_depth = self._parameter('max_depth', 20.0)
        output = pathlib.Path(self._parameter('output_dir', '~/.ros/depth_test')).expanduser()
        name = self._parameter('name', 'test')
        self._folder = output / f'{time.strftime("%Y%m%d-%H%M%S")}-{name}'

        self._scores = Scores()
        self._skipped = {'turning': 0, 'parked': 0, 'no odometry': 0, 'few points': 0}
        self._last = None       # (ns, camera pose) of the last picture scored
        self._k = None
        self._pictures = deque(maxlen=60)
        self._waiting = deque(maxlen=60)   # L2 messages whose poses are not in yet
        self._points = deque()             # (ns, points in the fixed frame)
        self._newest_cloud = 0
        self._file = self._rows = None
        self._shown = 0.0
        self._tf = Buffer(cache_time=Duration(seconds=30))
        self._tf_listener = TransformListener(self._tf, self)
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(CameraInfo, '/camera_depth/camera_info', self._on_info, reliable)
        self.create_subscription(Image, '/camera_depth/image', self._on_depth, reliable)
        self.create_subscription(PointCloud2, '/unilidar/cloud', self._on_cloud, qos_profile_sensor_data)
        self._view = self.create_publisher(CompressedImage, '/depth_vs_l2/image/compressed', 1)
        self.create_timer(0.1, self._work)
        self.create_timer(10.0, self._report)
        self.get_logger().info(f'comparing /camera_depth/image with /unilidar/cloud in {self._fixed}')

    def _parameter(self, name, default):
        self.declare_parameter(name, default)
        return self.get_parameter(name).value

    def _on_info(self, msg):
        self._k = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def _on_depth(self, msg):
        depth = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)
        self._pictures.append((nanoseconds(msg.header.stamp), msg.header.frame_id, depth))

    def _on_cloud(self, msg):
        self._newest_cloud = max(self._newest_cloud, nanoseconds(msg.header.stamp))
        self._waiting.append(msg)

    def _pose(self, target, source, ns):
        """T_target_source at a moment, or None if TF does not have it (yet)."""
        try:
            tf = self._tf.lookup_transform(target, source, Time(nanoseconds=ns))
        except TransformException:
            return None
        t, r = tf.transform.translation, tf.transform.rotation
        return pose_matrix((t.x, t.y, t.z), (r.x, r.y, r.z, r.w))

    def _place(self, msg):
        """An L2 message's points in the fixed frame, each slice from where the L2 was. False: not yet."""
        cloud = np.frombuffer(msg.data, dtype_from_fields(msg.fields, point_step=msg.point_step),
                              count=msg.width * msg.height)
        xyz = np.column_stack([cloud['x'], cloud['y'], cloud['z']]).astype(np.float64)
        # Nearer than 0.5 m is the car itself and its mast.
        ok = np.isfinite(xyz).all(axis=1) & (np.linalg.norm(xyz, axis=1) > 0.5)
        xyz, start = xyz[ok], nanoseconds(msg.header.stamp)
        if not len(xyz):
            return True
        offset = cloud['time'][ok].astype(float) if 'time' in cloud.dtype.names else np.zeros(len(xyz))
        edges = np.linspace(offset.min(), offset.max() + 1e-6, SLICES + 1)
        placed = []
        for low, high in zip(edges[:-1], edges[1:]):
            mask = (offset >= low) & (offset < high)
            if mask.any():
                moment = start + int((low + high) / 2 * 1e9)
                pose = self._pose(self._fixed, msg.header.frame_id, moment)
                if pose is None:
                    return False
                placed.append((moment, apply(pose, xyz[mask])))
        self._points.extend(placed)
        return True

    def _work(self):
        while self._waiting:
            if not self._place(self._waiting[0]):
                # Wait for its pose, unless it is so old that none will come.
                if self._newest_cloud - nanoseconds(self._waiting[0].header.stamp) < GIVE_UP_S * 1e9:
                    break
            self._waiting.popleft()
        placed_until = self._points[-1][0] if self._points else 0
        while self._pictures and self._k:
            ns, frame, depth = self._pictures[0]
            if placed_until < ns + self._window:
                if self._newest_cloud < ns + GIVE_UP_S * 1e9:
                    break
                self._skipped['no odometry'] += 1
            else:
                self._score(ns, frame, depth)
            self._pictures.popleft()
        oldest = (self._pictures[0][0] if self._pictures else placed_until) - 2 * self._window
        while self._points and self._points[0][0] < oldest:
            self._points.popleft()

    def _score(self, ns, frame, depth):
        camera = self._pose(self._fixed, frame, ns)
        before, after = (self._pose(self._fixed, frame, ns + d) for d in (-80_000_000, 80_000_000))
        base = self._pose(self._base, self._fixed, ns)
        if any(p is None for p in (camera, before, after, base)):
            self._skipped['no odometry'] += 1
            return
        if self._angle(before, after) / 0.16 > self._max_turn:
            self._skipped['turning'] += 1
            return
        if self._last and 0 <= ns - self._last[0] < 2e9 and self._angle(self._last[1], camera) < 5 and \
                np.linalg.norm(camera[:3, 3] - self._last[1][:3, 3]) < 0.1:
            self._skipped['parked'] += 1
            return
        near = [p for t, p in self._points if abs(t - ns) <= self._window]
        points = np.concatenate(near) if near else np.zeros((0, 3))
        index, u, v, lidar, seen = match(depth, self._k, apply(np.linalg.inv(camera), points), self._max_depth)
        if len(index) < 100:
            self._skipped['few points'] += 1
            return
        self._last = (ns, camera)
        error = self._scores.add(lidar, seen, apply(base, points[index])[:, 2])
        self._write(ns, len(index), error, float(np.median(seen / lidar)))
        if time.monotonic() - self._shown > 0.4 and self._view.get_subscription_count():
            self._shown = time.monotonic()
            self._show(ns, frame, depth, u, v, seen / lidar - 1)

    @staticmethod
    def _angle(a, b):
        cosine = (np.trace(a[:3, :3].T @ b[:3, :3]) - 1) / 2
        return math.degrees(math.acos(min(1.0, max(-1.0, cosine))))

    def _write(self, ns, points, error, ratio):
        if self._file is None:
            self._folder.mkdir(parents=True, exist_ok=True)
            self._file = (self._folder / 'pictures.csv').open('w', newline='')
            self._rows = csv.writer(self._file)
            self._rows.writerow(['stamp_ns', 'points', 'mean_error', 'median_ratio'])
        self._rows.writerow([ns, points, round(error, 4), round(ratio, 4)])

    def _show(self, ns, frame, depth, u, v, error):
        level = 255 * (1 - np.clip(depth / 10, 0, 1))
        picture = (cv2.applyColorMap(level.astype(np.uint8), cv2.COLORMAP_BONE) * 0.7).astype(np.uint8)
        for x, y, e in zip(u.tolist(), v.tolist(), error.tolist()):
            colour = (60, 60, 255) if e > Scores.LIMIT else (255, 120, 40) if e < -Scores.LIMIT else (60, 220, 60)
            cv2.circle(picture, (x, y), 2, colour, -1)
        ok, jpeg = cv2.imencode('.jpg', picture, [cv2.IMWRITE_JPEG_QUALITY, 75])
        if ok:
            msg = CompressedImage(format='jpeg', data=jpeg.tobytes())
            msg.header.stamp, msg.header.frame_id = Time(nanoseconds=ns).to_msg(), frame
            self._view.publish(msg)

    def _report(self):
        skipped = ', '.join(f'{n} {why}' for why, n in self._skipped.items() if n)
        if not self._scores.frames:
            self.get_logger().warning('nothing compared yet' + (f' (skipped: {skipped})' if skipped else
                                      ': it needs /camera_depth/image, /unilidar/cloud and the odometry'))
            return
        self._file.flush()
        self.get_logger().info(f'{self._scores.frames} pictures compared'
                               + (f' (skipped: {skipped})' if skipped else '') + '\n' + self._scores.table())

    def finish(self):
        if self._file is None:
            print('depth_vs_l2: nothing was compared')
            return
        self._file.close()
        (self._folder / 'summary.json').write_text(json.dumps(
            {'pictures': self._scores.frames, 'skipped': self._skipped, 'by_range': self._scores.summary()}, indent=1))
        print(f'\nCamera depth against the L2, {self._scores.frames} pictures\n{self._scores.table()}\n'
              f'"reads": + is too far. Saved in {self._folder}', flush=True)


def main():
    rclpy.init()
    node = DepthVsL2()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ctrl-C reaches this twice, from the terminal and from the launch.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.finish()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
