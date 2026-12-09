#!/usr/bin/env python3
"""Cloud accumulator: the last decay_s seconds of a lidar cloud as one cloud,
for Vizanti, whose point cloud widget has no decay (one L2 message is ~1/12 of
a sweep, so the latest message alone looks sparse).

Each incoming cloud is transformed into target_frame when it arrives (latest
TF), kept for decay_s, and every 1/rate_hz seconds the window is cut to the
z band, thinned to one point per voxel_m cube, and published as x, y, z.
While the car moves without an odometry (no odom frame yet, #56) the points
smear along its path: they are held in target_frame, which moves with it.

Parameters: input_topic, output_topic, target_frame, decay_s, rate_hz,
voxel_m, z_min, z_max (metres in target_frame).
"""
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32, dtype_from_fields
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from rc_hardware_control.cloud_accumulator import CloudWindow, transform_points, voxel_thin


class CloudAccumulator(Node):
    def __init__(self):
        super().__init__('cloud_accumulator')
        input_topic = self._parameter('input_topic', '/unilidar/cloud')
        output_topic = self._parameter('output_topic', '/unilidar/cloud_accumulated')
        self._frame = self._parameter('target_frame', 'base_footprint')
        decay_s = self._parameter('decay_s', 2.0)
        rate_hz = self._parameter('rate_hz', 2.0)
        self._voxel_m = self._parameter('voxel_m', 0.1)
        self._z_min = self._parameter('z_min', -100.0)
        self._z_max = self._parameter('z_max', 100.0)

        self._window = CloudWindow(decay_s)
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self._warned = set()
        self._publisher = self.create_publisher(PointCloud2, output_topic, 1)
        self.create_subscription(PointCloud2, input_topic, self._on_cloud, qos_profile_sensor_data)
        self.create_timer(1.0 / rate_hz, self._publish)
        self.get_logger().info(
            f'{input_topic} -> {output_topic} in {self._frame}: last {decay_s:g} s, '
            f'{rate_hz:g} Hz, {self._voxel_m:g} m voxels, z in [{self._z_min:g}, {self._z_max:g}]')

    def _parameter(self, name, default):
        self.declare_parameter(name, default)
        return self.get_parameter(name).value

    def _warn_once(self, reason):
        if reason not in self._warned:
            self._warned.add(reason)
            self.get_logger().warning(reason)

    def _now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_cloud(self, msg: PointCloud2):
        try:
            tf = self._tf.lookup_transform(self._frame, msg.header.frame_id, Time())
        except TransformException as error:
            self._warn_once(f'skipping clouds: {error}')
            return
        # Straight from the bytes: Humble's read_points_numpy refuses the L2's
        # mixed field types, and read_points cost half a core at 12 Hz.
        dtype = dtype_from_fields(msg.fields, point_step=msg.point_step)
        cloud = np.frombuffer(msg.data, dtype=dtype, count=msg.width * msg.height)
        points = np.column_stack([cloud['x'], cloud['y'], cloud['z']]).astype(np.float64)
        points = points[np.isfinite(points).all(axis=1)]
        t, r = tf.transform.translation, tf.transform.rotation
        points = transform_points(points, (t.x, t.y, t.z), (r.x, r.y, r.z, r.w))
        points = points[(points[:, 2] >= self._z_min) & (points[:, 2] <= self._z_max)]
        self._window.add(self._now_s(), voxel_thin(points, self._voxel_m))

    def _publish(self):
        points = voxel_thin(self._window.points(self._now_s()), self._voxel_m)
        header = Header(frame_id=self._frame, stamp=self.get_clock().now().to_msg())
        self._publisher.publish(create_cloud_xyz32(header, points.astype(np.float32)))


def main():
    rclpy.init()
    node = CloudAccumulator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
