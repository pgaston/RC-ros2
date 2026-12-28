"""The L2's range correction: against the tape, and through the node (needs rclpy)."""
import os
import pathlib
import signal
import subprocess
import sys
import time

import numpy as np
import pytest

from rc_hardware_control import l2_range

PACKAGE_ROOT = pathlib.Path(__file__).resolve().parents[1]
FIELDS = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('pad', 'V4'),
                   ('intensity', '<f4'), ('ring', '<u4'), ('time', '<f4'), ('end', 'V4')])


@pytest.mark.parametrize('tape, read', [(1.067, 1.206), (3.035, 3.292)])
def test_the_taped_walls_come_out_within_5_cm(tape, read):
    # Straight ahead of the scan centre, square to the wall.
    x, _, _ = l2_range.correct([[read, 0.0, l2_range.SCAN_CENTRE[2]]])[0]
    assert x == pytest.approx(tape, abs=0.05)


def test_points_move_along_their_rays_from_the_scan_centre():
    points = np.random.default_rng(0).uniform(-5, 5, (100, 3))
    before, after = points - l2_range.SCAN_CENTRE, l2_range.correct(points) - l2_range.SCAN_CENTRE
    assert np.allclose(after * l2_range.DIVISOR, before)
    assert np.allclose(l2_range.correct(points, 1.0), points)
    with pytest.raises(ValueError):
        l2_range.correct(points, 0.0)


def make_cloud(n=50):
    cloud = np.zeros(n, FIELDS)
    rng = np.random.default_rng(1)
    for name in ('x', 'y', 'z', 'intensity', 'time'):
        cloud[name] = rng.uniform(-5, 5, n)
    cloud['ring'] = np.arange(n)
    return cloud


def test_only_the_coordinates_change_and_the_input_is_left_alone():
    cloud = make_cloud()
    data = cloud.tobytes()
    out = np.frombuffer(l2_range.correct_fields(data, FIELDS), FIELDS)
    assert data == cloud.tobytes()
    for name in ('intensity', 'ring', 'time'):
        assert np.array_equal(out[name], cloud[name])
    expected = l2_range.correct(np.stack([cloud[k] for k in 'xyz'], axis=1))
    assert np.allclose(np.stack([out[k] for k in 'xyz'], axis=1), expected, atol=1e-5)


def test_the_node_publishes_the_corrected_cloud():
    rclpy = pytest.importorskip('rclpy')
    from sensor_msgs.msg import PointCloud2, PointField
    os.environ['ROS_DOMAIN_ID'] = str(100 + os.getpid() % 100)
    env = {**os.environ, 'PYTHONPATH': f"{PACKAGE_ROOT}{os.pathsep}{os.environ.get('PYTHONPATH', '')}"}
    corrector = subprocess.Popen([sys.executable, str(PACKAGE_ROOT / 'scripts' / 'l2_range_corrector.py'),
                                  '--ros-args', '-p', 'divisor:=2.0'], env=env)
    rclpy.init()
    node = rclpy.create_node('l2_range_test')
    try:
        out = []
        publisher = node.create_publisher(PointCloud2, l2_range.RAW_CLOUD, 10)
        node.create_subscription(PointCloud2, l2_range.CORRECTED_CLOUD, out.append, 10)
        cloud = make_cloud()
        msg = PointCloud2(height=1, width=len(cloud), point_step=FIELDS.itemsize,
                          row_step=len(cloud) * FIELDS.itemsize, is_dense=True, data=cloud.tobytes())
        msg.fields = [PointField(name=k, offset=FIELDS.fields[k][1], datatype=6 if k == 'ring' else 7, count=1)
                      for k in ('x', 'y', 'z', 'intensity', 'ring', 'time')]
        msg.header.frame_id, msg.header.stamp.sec = 'unilidar_lidar', 1234
        end = time.monotonic() + 15
        while not out:
            assert time.monotonic() < end, 'no corrected cloud'
            publisher.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.1)
        assert out[0].header == msg.header and out[0].fields == msg.fields
        assert out[0].data.tobytes() == l2_range.correct_fields(cloud.tobytes(), FIELDS, 2.0)
    finally:
        corrector.send_signal(signal.SIGINT)
        corrector.wait(timeout=10)
        node.destroy_node()
        rclpy.shutdown()
