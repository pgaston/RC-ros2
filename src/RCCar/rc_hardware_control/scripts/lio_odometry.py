#!/usr/bin/env python3
"""LIO odometry: odom -> base_footprint (TF and /odom) from Point-LIO's pose of
the L2's IMU (#56). Point-LIO's own TF is kept off the car's tree (remapped in
the launch); this node is the only publisher of odom -> base_footprint.

odom is where base_footprint started, level (Point-LIO aligns its world to
gravity) and facing the car's starting heading. The mount (the IMU's pose in
base_footprint) is read once from TF, so it follows the URDF and mount TF.

The twist in /odom is zero: nothing drives on it yet (no VESC), and Point-LIO's
velocity is in its world frame. Fill it in before the controller uses /odom.

If the pose moves faster than max_speed_mps, or no pose comes for max_gap_s, the odometry has diverged (the
L2 cloud stopped and Point-LIO coasted on the IMU): this node stops publishing
for good and logs an error, so nothing draws or plans on a wrong pose. Restart
the launch; the Perception watchdog (#60) will do that itself.

Parameters: odometry_topic, odom_frame, base_frame, imu_frame, max_speed_mps, max_gap_s.
"""
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from rc_hardware_control.lio_odometry import JumpGuard, OdomFrame, pose_matrix, quaternion_xyzw


class LioOdometry(Node):
    def __init__(self):
        super().__init__('lio_odometry')
        topic = self._parameter('odometry_topic', '/aft_mapped_to_init')
        self._odom_frame = self._parameter('odom_frame', 'odom')
        self._base_frame = self._parameter('base_frame', 'base_footprint')
        self._imu_frame = self._parameter('imu_frame', 'unilidar_imu')
        # The car tops out near 2 m/s and walking with the L2 is ~1.5 m/s.
        # Poses come once per scan (~0.08 s); a second without one means the cloud stopped.
        self._guard = JumpGuard(self._parameter('max_speed_mps', 5.0),
                                self._parameter('max_gap_s', 1.0))

        self._frame = None
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self._broadcaster = TransformBroadcaster(self)
        self._publisher = self.create_publisher(Odometry, '/odom', 10)
        self.create_subscription(Odometry, topic, self._on_odometry, 10)
        self._warned = False
        self.get_logger().info(
            f'{topic} -> {self._odom_frame} -> {self._base_frame} (IMU frame {self._imu_frame})')

    def _parameter(self, name, default):
        self.declare_parameter(name, default)
        return self.get_parameter(name).value

    def _mount(self):
        """The IMU's pose in base_footprint, or None until TF has it."""
        try:
            tf = self._tf.lookup_transform(self._base_frame, self._imu_frame, Time())
        except TransformException as error:
            if not self._warned:
                self._warned = True
                self.get_logger().warning(f'waiting for the mount: {error}')
            return None
        t, r = tf.transform.translation, tf.transform.rotation
        self.get_logger().info(f'mount {self._base_frame} -> {self._imu_frame} read; odom starts here')
        return pose_matrix((t.x, t.y, t.z), (r.x, r.y, r.z, r.w))

    def _on_odometry(self, msg: Odometry):
        if self._frame is None:
            mount = self._mount()
            if mount is None:
                return
            self._frame = OdomFrame(mount)
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        stamp_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self._guard.tripped:
            return
        if not self._guard.check(stamp_s, (p.x, p.y, p.z)):
            self.get_logger().error(
                f'{self._guard.tripped}: the L2 cloud likely stopped and Point-LIO lost track. '
                f'No more {self._odom_frame} -> {self._base_frame}; restart the launch.')
            return
        base = self._frame.base_in_odom(pose_matrix((p.x, p.y, p.z), (q.x, q.y, q.z, q.w)))
        x, y, z = base[:3, 3]
        qx, qy, qz, qw = quaternion_xyzw(base)

        tf = TransformStamped()
        tf.header.stamp = msg.header.stamp
        tf.header.frame_id = self._odom_frame
        tf.child_frame_id = self._base_frame
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = x, y, z
        tf.transform.rotation.x, tf.transform.rotation.y = qx, qy
        tf.transform.rotation.z, tf.transform.rotation.w = qz, qw
        self._broadcaster.sendTransform(tf)

        odom = Odometry()
        odom.header = tf.header
        odom.child_frame_id = self._base_frame
        odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = x, y, z
        odom.pose.pose.orientation = tf.transform.rotation
        odom.pose.covariance = msg.pose.covariance
        self._publisher.publish(odom)


def main():
    rclpy.init()
    node = LioOdometry()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
