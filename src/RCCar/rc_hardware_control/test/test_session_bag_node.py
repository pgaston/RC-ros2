"""Session bag through its real recorder: killed, it is reported and comes back
in a new MCAP bag; Ctrl-C closes the bag. Each bag has the URDF with it. Needs rclpy (the Isaac image).
"""
import os
import pathlib
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import pytest

rclpy = pytest.importorskip('rclpy')
from rclpy.qos import QoSDurabilityPolicy, QoSProfile  # noqa: E402
from std_msgs.msg import String  # noqa: E402

PACKAGE_ROOT = pathlib.Path(__file__).resolve().parents[1]


def recorder_pids(directory):
    pids = []
    for entry in pathlib.Path('/proc').iterdir():
        try:
            argv = (entry / 'cmdline').read_bytes().decode().split('\0')
        except (OSError, UnicodeDecodeError):
            continue
        if 'record' in argv and any(a.startswith(f'{directory}/session_') for a in argv):
            pids.append(int(entry.name))
    return pids


def test_a_killed_recorder_is_reported_and_restarted(tmp_path):
    os.environ['ROS_DOMAIN_ID'] = str(100 + os.getpid() % 100)
    env = {**os.environ, 'PYTHONPATH': f"{PACKAGE_ROOT}{os.pathsep}{os.environ.get('PYTHONPATH', '')}"}
    proc = subprocess.Popen([
        sys.executable, str(PACKAGE_ROOT / 'scripts' / 'session_bag.py'), '--ros-args',
        '-p', f'output_dir:={tmp_path}', '-p', 'topics:=[/bag_test]',
        '-p', f"storage_config:={PACKAGE_ROOT / 'config' / 'session_bag_mcap.yaml'}",
    ], env=env)
    rclpy.init()
    node = rclpy.create_node('session_bag_test')
    statuses = []
    node.create_subscription(
        String, '/session_bag/status', lambda m: statuses.append(m.data),
        QoSProfile(depth=10, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
    publisher = node.create_publisher(String, '/bag_test', 10)

    def wait(predicate, what, timeout_s=30.0):
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            publisher.publish(String(data='MARKER' + 'x' * 1000))
            rclpy.spin_once(node, timeout_sec=0.05)
            if predicate():
                return
        raise AssertionError(f'timed out waiting for {what}; statuses {statuses}')

    def recorded():
        # On disk while still recording: not held back in a chunk.
        return [f for f in tmp_path.glob('session_*/*.mcap') if b'MARKER' in f.read_bytes()]

    try:
        wait(lambda: any(s.startswith('recording: ') for s in statuses), 'the first recording status')
        wait(lambda: len(recorded()) == 1, 'the first bag to hold messages')
        (pid,) = recorder_pids(tmp_path)
        os.kill(pid, signal.SIGKILL)
        wait(lambda: any('NOT RECORDING' in s for s in statuses), 'the death to be reported')
        wait(lambda: len(recorded()) == 2, 'a second bag to hold messages')
        assert statuses[-1].startswith('recording: ')
        assert recorder_pids(tmp_path) != [pid]
        wait(lambda: len(list(tmp_path.glob('session_*/recorded.urdf'))) == 2, 'the URDF in both bags')
        for urdf in tmp_path.glob('session_*/recorded.urdf'):
            links = {link.get('name') for link in ET.parse(urdf).getroot().findall('link')}
            assert {'base_footprint', 'unilidar_lidar', 'camera_link'} <= links
            assert '<!-- rccar: {"commit": "' in urdf.read_text()

        proc.send_signal(signal.SIGINT)
        proc.wait(timeout=8)
        assert recorder_pids(tmp_path) == []
        second = statuses[-1].split(': ', 1)[1]
        assert (pathlib.Path(second) / 'metadata.yaml').exists(), 'Ctrl-C closes the bag'
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait()
        for pid in recorder_pids(tmp_path):
            os.kill(pid, signal.SIGKILL)
        node.destroy_node()
        rclpy.shutdown()
