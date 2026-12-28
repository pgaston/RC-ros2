"""L2 IMU leveler through its ROS interface: silent until it has seen the floor
with the car parked, then the readings of that still window and every later one
come out, none from before it (Point-LIO levels itself on the first), with
gravity along the floor's normal and nothing else changed. Needs rclpy (the
Isaac image); about 10 s.
"""
import os
import pathlib
import signal
import subprocess
import sys
import time

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
from geometry_msgs.msg import TransformStamped  # noqa: E402
from rclpy.qos import QoSProfile  # noqa: E402
from rclpy.serialization import deserialize_message, serialize_message  # noqa: E402
from sensor_msgs.msg import Imu, PointCloud2  # noqa: E402
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32  # noqa: E402
from std_msgs.msg import Header  # noqa: E402
from tf2_ros import StaticTransformBroadcaster  # noqa: E402

from rc_hardware_control.imu_leveling import RawImu  # noqa: E402

PACKAGE_ROOT = pathlib.Path(__file__).resolve().parents[1]
LEVELER = PACKAGE_ROOT / 'scripts' / 'l2_imu_leveler.py'
HEIGHT = 0.44
MOVING = 100   # readings before this one are of a turning car


def reading(index, frame_id='unilidar_imu'):
    msg = Imu()
    msg.header.frame_id = frame_id
    msg.header.stamp.sec, msg.header.stamp.nanosec = 1000 + index // 100, index % 100 * 10_000_000
    msg.angular_velocity.z = 0.001 if index >= MOVING else 0.5
    msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = -1.8, 0.8, -10.0
    return msg


@pytest.mark.parametrize('frame_id', ['', 'abc', 'unilidar_imu', 'x' * 16])
def test_raw_readings_match_the_message(frame_id):
    msg = reading(123, frame_id)
    raw = RawImu(serialize_message(msg))
    assert raw.stamp_s == pytest.approx(1001.23)
    assert raw.accel == (-1.8, 0.8, -10.0)
    assert raw.gyro == (0.0, 0.0, 0.001)
    out = deserialize_message(raw.without((-1.8, 0.8, -0.19)), Imu)
    assert out.linear_acceleration.z == pytest.approx(-9.81)
    out.linear_acceleration = msg.linear_acceleration
    assert out == msg


def test_silent_until_the_floor_is_seen_then_every_reading_is_level():
    os.environ['ROS_DOMAIN_ID'] = str(100 + os.getpid() % 100)
    env = {**os.environ, 'PYTHONPATH': f"{PACKAGE_ROOT}{os.pathsep}{os.environ.get('PYTHONPATH', '')}"}
    leveler = subprocess.Popen([sys.executable, str(LEVELER), '--ros-args', '-p', 'window_s:=1.0'], env=env)
    rclpy.init()
    node = rclpy.create_node('l2_imu_leveler_test')
    try:
        mount = TransformStamped()   # upside down: half a turn about x
        mount.header.frame_id, mount.child_frame_id = 'base_footprint', 'unilidar_lidar'
        mount.transform.translation.z = HEIGHT
        mount.transform.rotation.x, mount.transform.rotation.w = 1.0, 0.0
        broadcaster = StaticTransformBroadcaster(node)
        broadcaster.sendTransform(mount)
        imu = node.create_publisher(Imu, '/unilidar/imu', 100)
        cloud = node.create_publisher(PointCloud2, '/unilidar/cloud_corrected', 10)
        out = []
        node.create_subscription(Imu, '/unilidar/imu_leveled', out.append, QoSProfile(depth=5000))
        end = time.monotonic() + 15
        while imu.get_subscription_count() < 1 or cloud.get_subscription_count() < 1:
            assert time.monotonic() < end, 'the leveler did not start'
            time.sleep(0.05)

        xy = np.random.default_rng(0).uniform(-1.5, 1.5, (1000, 2))
        floor = np.column_stack([xy, np.full(len(xy), HEIGHT)]).astype(np.float32)
        sent = 0

        def run(seconds, with_cloud):
            nonlocal sent
            for _ in range(int(seconds * 100)):
                msg = reading(sent)
                imu.publish(msg)
                if with_cloud and sent % 8 == 0:
                    header = Header(frame_id='unilidar_lidar', stamp=msg.header.stamp)
                    cloud.publish(create_cloud_xyz32(header, floor))
                sent += 1
                rclpy.spin_once(node, timeout_sec=0.0)
                time.sleep(0.01)

        run(2.5, with_cloud=False)
        assert out == [], 'no floor seen yet'
        run(4.0, with_cloud=True)
        end = time.monotonic() + 5
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        stamps = [round((m.header.stamp.sec - 1000) * 100 + m.header.stamp.nanosec / 1e7) for m in out]
        assert stamps == list(range(stamps[0], sent)), 'none lost or out of order'
        assert MOVING <= stamps[0] < 400, 'from the still window on, not before'
        for msg in (out[0], out[-1]):
            a = msg.linear_acceleration
            assert (a.x, a.y, a.z) == pytest.approx((0.0, 0.0, -9.81), abs=0.02)
            assert msg.angular_velocity.z == 0.001
    finally:
        leveler.send_signal(signal.SIGINT)
        leveler.wait(timeout=10)
        node.destroy_node()
        rclpy.shutdown()
