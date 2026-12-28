#!/usr/bin/env python3
"""Session bag: runs `ros2 bag record` for the whole session and restarts it if it dies.

On 2026-11-29 the recorder aborted mid-session (most likely a reader held the SQLite bag
locked) and the launch carried on, so a drive went unrecorded unnoticed. So
the bag is MCAP, which has no lock for a reader to hold, and a recorder that
exits is reported as an error and started again into a new bag, after a delay
that doubles up to max_restart_delay_s while it keeps dying.

Publishes '<state>: <reason>' on status_topic (std_msgs/String, transient local
with depth 1), one message per change. States: recording (the reason is the
bag's path), restarting. 'recording' means the recorder process is running.

Each bag's folder also gets recorded.urdf, the car's URDF as it was when this
started (urdf_snapshot.py), so the bag says where its sensors were. Without it
the bag is recorded all the same, and the log says why.

Parameters: topics, output_dir, storage_config ('' for none), status_topic,
restart_delay_s, max_restart_delay_s.
"""
import os
import subprocess
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from std_msgs.msg import String

from rc_hardware_control.supervised_process import SupervisedProcess
from rc_hardware_control.urdf_snapshot import snapshot

# Launch escalates to SIGTERM 5 s after Ctrl-C; the recorder gets SIGKILL before that.
SHUTDOWN_TIMEOUT_S = 4.0
# A recorder that ran this long was healthy: the next restart delay starts over.
HEALTHY_AFTER_S = 60.0


class SessionBag(Node):
    def __init__(self):
        super().__init__('session_bag')
        self._topics = list(self.declare_parameter('topics', ['/goal_relay/status']).value)
        self._dir = os.path.expanduser(self.declare_parameter('output_dir', '~/.ros/bags').value)
        self._config = self.declare_parameter('storage_config', '').value
        status_topic = self.declare_parameter('status_topic', '/session_bag/status').value
        self._first_delay = self.declare_parameter('restart_delay_s', 1.0).value
        self._max_delay = self.declare_parameter('max_restart_delay_s', 60.0).value
        self._delay = self._first_delay
        self._status = self.create_publisher(
            String, status_topic, QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
        self._process = None
        try:
            self._urdf = snapshot()
        except (OSError, subprocess.SubprocessError) as e:
            self._urdf = None
            self.get_logger().error(f'the bags will not have the URDF with them: {e}')
        self._urdf_for = None   # the bag still to be given it
        self._start_at = time.monotonic()
        self._started_at = 0.0
        self._tick()
        self.create_timer(0.2, self._tick)

    def _bag_path(self):
        base = path = os.path.join(self._dir, 'session_' + time.strftime('%Y%m%d-%H%M%S'))
        n = 1
        while os.path.exists(path):   # ros2 bag refuses an existing directory
            n += 1
            path = f'{base}_{n}'
        return path

    def _start(self, now):
        try:
            os.makedirs(self._dir, exist_ok=True)
            path = self._bag_path()
            command = ['ros2', 'bag', 'record', '-s', 'mcap', '-o', path]
            if self._config:
                command += ['--storage-config-file', self._config]
            process = SupervisedProcess(command + self._topics, SHUTDOWN_TIMEOUT_S)
            process.start()
        except OSError as e:
            self._failed(now, f'cannot start the recorder: {e}')
            return
        self._process = process
        self._started_at = now
        self._urdf_for = path if self._urdf else None
        self._report(f'recording: {path}')

    def _keep_urdf(self):
        """Once the recorder has made its folder: it refuses one that exists."""
        if self._urdf_for is None or not os.path.isdir(self._urdf_for):
            return
        path, self._urdf_for = os.path.join(self._urdf_for, 'recorded.urdf'), None
        try:
            with open(path, 'w') as f:
                f.write(self._urdf)
        except OSError as e:
            self.get_logger().error(f'the URDF is not with this bag: {e}')

    def _tick(self):
        now = time.monotonic()
        self._keep_urdf()
        if self._process is None:
            if now >= self._start_at:
                self._start(now)
            return
        code = self._process.poll(now)
        if code is None:
            return
        self._process = None
        if now - self._started_at >= HEALTHY_AFTER_S:
            self._delay = self._first_delay
        self._failed(now, f'the recorder exited with code {code}')

    def _failed(self, now, why):
        self._start_at = now + self._delay
        self._report(f'restarting: {why}; NOT RECORDING, next try in {self._delay:.0f} s', error=True)
        self._delay = min(self._delay * 2.0, self._max_delay)

    def _report(self, text, error=False):
        if error:
            self.get_logger().error(text)
        else:
            self.get_logger().info(text)
        self._status.publish(String(data=text))

    def shutdown(self):
        if self._process is not None:
            self._process.shutdown(SHUTDOWN_TIMEOUT_S)


def main(args=None):
    rclpy.init(args=args)
    node = SessionBag()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass   # launch stops us with SIGINT; rclpy has already begun shutting down
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
