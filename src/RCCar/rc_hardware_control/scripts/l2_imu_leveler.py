#!/usr/bin/env python3
"""L2 IMU leveler: corrects the L2's accelerometer for its error at this
power-up, between the driver and Point-LIO (see imu_leveling.py for why).

    /unilidar/imu, /unilidar/cloud_corrected -> /unilidar/imu_leveled

At start it publishes nothing until the car has stood still for window_s with
the floor in view. It fits the floor in the cloud, takes the accelerometer's
offset from it, then publishes that still window's readings and every later
one, corrected. Earlier readings are dropped: Point-LIO levels itself on its
first 0.4 s of IMU, so if those were taken moving its floor slopes (3 deg on the
bag of 2026-12-28 09:11). It skips clouds from before its first reading. Point-LIO waits for its IMU, so there is no odometry until then and
the Perception watchdog holds the car. Start the car parked on level floor.

While it cannot level (moving, no floor, an error beyond max_error_deg) it logs
why and keeps trying; the watchdog restarts the bring-up after its grace.
Only linear_acceleration is changed; Point-LIO does not read the orientation.

Parameters: window_s, max_error_deg, base_frame, cloud_frame.
"""
from collections import deque

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, PointCloud2
from sensor_msgs_py.point_cloud2 import dtype_from_fields
from tf2_ros import Buffer, TransformException, TransformListener

from rc_hardware_control.imu_leveling import (LevelingError, RawImu, accel_offset, angle_deg,
                                              fit_floor, is_still)
from rc_hardware_control.l2_range import CORRECTED_CLOUD
from rc_hardware_control.lio_odometry import pose_matrix

# Readings held while levelling: over a minute at 250 Hz, longer than the watchdog's grace.
MAX_HELD = 20000
MOUNT_WARN_DEG = 3.0
WARN_PERIOD_S = 5.0


def stamp_s(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def vector(v):
    return (v.x, v.y, v.z)


class ImuLeveler(Node):
    def __init__(self):
        super().__init__('l2_imu_leveler')
        self._window_s = self._parameter('window_s', 3.0)
        self._max_error_deg = self._parameter('max_error_deg', 20.0)
        self._base_frame = self._parameter('base_frame', 'base_footprint')
        self._cloud_frame = self._parameter('cloud_frame', 'unilidar_lidar')

        self._offset = None
        self._held = deque(maxlen=MAX_HELD)
        self._clouds = deque()
        self._last_warning_s = None
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        # Reliable, as Point-LIO subscribes, and deep enough for the held readings.
        self._publisher = self.create_publisher(Imu, '/unilidar/imu_leveled', QoSProfile(depth=MAX_HELD))
        self.create_subscription(Imu, '/unilidar/imu', self._on_imu, QoSProfile(depth=1000), raw=True)
        self._cloud_subscription = self.create_subscription(
            PointCloud2, CORRECTED_CLOUD, self._on_cloud, qos_profile_sensor_data)
        self._timer = self.create_timer(0.5, self._try_to_level)
        self.get_logger().info(f'levelling the L2 IMU: keep the car parked for {self._window_s:g} s')

    def _parameter(self, name, default):
        self.declare_parameter(name, default)
        return self.get_parameter(name).value

    def _on_imu(self, data):
        reading = RawImu(data)
        if self._offset is None:
            self._held.append(reading)
        else:
            self._publisher.publish(reading.without(self._offset))

    def _on_cloud(self, msg):
        data = np.frombuffer(msg.data, dtype=dtype_from_fields(msg.fields, point_step=msg.point_step))
        points = np.stack([data['x'], data['y'], data['z']], axis=1)
        self._clouds.append((stamp_s(msg), points[np.isfinite(points).all(axis=1)]))
        while self._clouds[-1][0] - self._clouds[0][0] > self._window_s:
            self._clouds.popleft()

    def _wait(self, reason):
        now_s = self.get_clock().now().nanoseconds * 1e-9
        if self._last_warning_s is None or now_s - self._last_warning_s >= WARN_PERIOD_S:
            self._last_warning_s = now_s
            self.get_logger().warning(f'not levelled yet, so no odometry: {reason}')

    def _try_to_level(self):
        if not self._held or not self._clouds:
            return
        end = self._held[-1].stamp_s
        if end - self._held[0].stamp_s < self._window_s:
            return
        window = [m for m in self._held if m.stamp_s >= end - self._window_s]
        clouds = [points for stamp, points in self._clouds if stamp >= end - self._window_s]
        if len(clouds) < 5 * self._window_s:
            return self._wait('the L2 cloud is missing or has gaps')
        accel = np.array([m.accel for m in window])
        gyro = np.array([m.gyro for m in window])
        if not is_still(accel, gyro):
            return self._wait('the car is moving')
        try:
            tf = self._tf.lookup_transform(self._base_frame, self._cloud_frame, Time())
        except TransformException as error:
            return self._wait(f'no mount in TF: {error}')
        t, r = tf.transform.translation, tf.transform.rotation
        mount_up = pose_matrix(vector(t), (r.x, r.y, r.z, r.w))[2, :3]
        mean = accel.mean(axis=0)
        try:
            normal, height = fit_floor(np.concatenate(clouds), mount_up, t.z)
            offset = accel_offset(mean, normal, self._max_error_deg)
        except LevelingError as error:
            return self._wait(str(error))

        self._offset = [float(v) for v in offset]
        self.get_logger().info(
            f'levelled: the IMU was {angle_deg(mean, normal):.1f} deg from the floor; '
            f'offset {np.round(offset, 2).tolist()} m/s^2, L2 {height:.3f} m above the floor')
        off_mount = angle_deg(normal, mount_up)
        if off_mount > MOUNT_WARN_DEG:
            self.get_logger().warning(
                f'the floor is {off_mount:.1f} deg from the L2 mount in the URDF: '
                'is the car leaning, or has the mount moved?')
        self._timer.cancel()
        self.destroy_subscription(self._cloud_subscription)
        self._clouds.clear()
        self._held.clear()
        for reading in window:
            self._publisher.publish(reading.without(self._offset))


def main():
    rclpy.init()
    node = ImuLeveler()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
