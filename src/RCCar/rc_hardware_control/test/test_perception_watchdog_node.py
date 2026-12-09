"""Perception watchdog through its ROS interface, against fake_perception.py:
a bring-up that publishes the watched streams, stalls while ignoring SIGINT,
and publishes again once restarted. Asserts the status sequence, that the car
is held exactly while perception is not healthy, that Goals are cancelled once
on the restart, and that nothing is left running after the watchdog exits.
A second test has the L2 link down: held, said so, never restarted.
Three more cover the pose (#25, #60): a jump in odom restarts perception, a
Correction (map -> odom) does not, and driving without motion latches a hold
until the reset service.
Needs rclpy (the Isaac image); about 60 s.
"""
import os
import pathlib
import signal
import subprocess
import sys
import time

import pytest

rclpy = pytest.importorskip('rclpy')
from action_msgs.srv import CancelGoal  # noqa: E402
from geometry_msgs.msg import Twist, TwistStamped  # noqa: E402
from rclpy.qos import QoSDurabilityPolicy, QoSProfile  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

TEST_DIR = pathlib.Path(__file__).resolve().parent
PACKAGE_ROOT = TEST_DIR.parent
WATCHDOG = PACKAGE_ROOT / 'scripts' / 'perception_watchdog.py'
FAKE = TEST_DIR / 'fake_perception.py'


def ros_list(items):
    return '[' + ', '.join(f"'{i}'" for i in items) + ']'


@pytest.fixture
def ros_env(tmp_path):
    env = dict(os.environ)
    env['ROS_DOMAIN_ID'] = str(100 + os.getpid() % 100)
    env['PYTHONPATH'] = f"{PACKAGE_ROOT}{os.pathsep}{env.get('PYTHONPATH', '')}"
    os.environ['ROS_DOMAIN_ID'] = env['ROS_DOMAIN_ID']
    return env


def test_a_stalled_bring_up_is_held_restarted_and_cleaned_up(tmp_path, ros_env):
    runs_file = tmp_path / 'runs'
    command = [sys.executable, str(FAKE), '--runs-file', str(runs_file), '--stall-after', '4']
    watchdog = subprocess.Popen([
        sys.executable, str(WATCHDOG), '--ros-args',
        '-p', f'command:={ros_list(command)}',
        '-p', "link_interface:=''",
        '-p', 'restart_after_s:=2.0',
        '-p', 'startup_grace_s:=10.0',
        '-p', 'restart_delay_s:=1.0',
        '-p', 'stop_timeout_s:=1.0',
    ], env=ros_env)

    rclpy.init()
    node = rclpy.create_node('watchdog_test')
    statuses, holds, cancels = [], [], []
    node.create_subscription(
        String, '/perception/status', lambda m: statuses.append((time.monotonic(), m.data)),
        QoSProfile(depth=10, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(Twist, '/cmd_vel_hold', lambda m: holds.append(time.monotonic()), 50)

    def on_cancel(request, response):
        cancels.append(time.monotonic())
        return response
    node.create_service(CancelGoal, '/navigate_to_pose/_action/cancel_goal', on_cancel)

    try:
        deadline = time.monotonic() + 40.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            healthy_count = sum(1 for _, s in statuses if s == 'healthy')
            if healthy_count >= 2 and time.monotonic() - statuses[-1][0] > 1.0:
                break
        sequence = [s.split(':')[0] for _, s in statuses]
        assert healthy_count >= 2, statuses

        first_healthy = sequence.index('healthy')
        after = sequence[first_healthy:]
        assert after[:2] == ['healthy', 'stale'], statuses
        # Every stream stops at once; whichever published last longest ago restarts it.
        assert any(s.startswith('restarting: ') and s.endswith(' silent for 2 s')
                   for _, s in statuses), statuses
        restart = after.index('restarting')
        assert after[restart + 1] == 'down', statuses
        assert 'healthy' in after[restart:], statuses

        assert runs_file.read_text().count('run') == 2
        assert len(cancels) == 1

        # Held exactly while not healthy: no hold inside a healthy window, some outside.
        changes = statuses + [(time.monotonic(), 'end')]
        for (t, status), (t_next, _) in zip(changes, changes[1:]):
            inside = [h for h in holds if t + 0.2 < h < t_next - 0.2]
            if status == 'healthy':
                assert not inside, (status, t, inside[:3])
            elif t_next - t > 0.5:
                assert inside, (status, t)
    finally:
        watchdog.send_signal(signal.SIGINT)
        try:
            watchdog.wait(timeout=15)
        finally:
            if watchdog.poll() is None:
                watchdog.kill()
        node.destroy_node()
        rclpy.try_shutdown()

    leftovers = subprocess.run(['pgrep', '-f', str(runs_file)], capture_output=True, text=True)
    assert leftovers.stdout == '', leftovers.stdout

    # The restart after a healthy run is a plain one.
    assert runs_file.read_text().splitlines() == ['run', 'run']


def test_a_link_down_holds_and_says_so_without_restarting(tmp_path, ros_env):
    runs_file = tmp_path / 'runs'
    command = [sys.executable, str(FAKE), '--runs-file', str(runs_file)]
    watchdog = subprocess.Popen([
        sys.executable, str(WATCHDOG), '--ros-args',
        '-p', f'command:={ros_list(command)}',
        '-p', 'link_interface:=nolink0',   # no such interface: the link is down
        '-p', 'restart_after_s:=2.0',
        '-p', 'startup_grace_s:=3.0',
        '-p', 'restart_delay_s:=1.0',
        '-p', 'stop_timeout_s:=1.0',
    ], env=ros_env)

    rclpy.init()
    node = rclpy.create_node('watchdog_link_test')
    statuses, holds = [], []
    node.create_subscription(
        String, '/perception/status', lambda m: statuses.append(m.data),
        QoSProfile(depth=10, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(Twist, '/cmd_vel_hold', lambda m: holds.append(time.monotonic()), 50)
    try:
        end = time.monotonic() + 8.0   # past restart_after_s and the startup grace
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert 'stale: L2 link down: no interface nolink0' in statuses, statuses
        assert not any(s.startswith('restarting') for s in statuses), statuses
        assert 'healthy' not in statuses
        assert len(holds) > 50
    finally:
        watchdog.send_signal(signal.SIGINT)
        try:
            watchdog.wait(timeout=15)
        finally:
            if watchdog.poll() is None:
                watchdog.kill()
        node.destroy_node()
        rclpy.try_shutdown()

    assert runs_file.read_text().splitlines() == ['run']
    leftovers = subprocess.run(['pgrep', '-f', str(runs_file)], capture_output=True, text=True)
    assert leftovers.stdout == '', leftovers.stdout


def run_pose_test(tmp_path, ros_env, fake_args, body):
    command = [sys.executable, str(FAKE), '--runs-file', str(tmp_path / 'runs'), *fake_args]
    watchdog = subprocess.Popen([
        sys.executable, str(WATCHDOG), '--ros-args', '-p', f'command:={ros_list(command)}',
        '-p', "link_interface:=''",
        '-p', 'restart_delay_s:=1.0', '-p', 'stop_timeout_s:=1.0'], env=ros_env)
    rclpy.init()
    node = rclpy.create_node('watchdog_pose_test')
    seen = {'statuses': [], 'holds': [], 'cancels': []}
    node.create_subscription(
        String, '/perception/status', lambda m: seen['statuses'].append(m.data),
        QoSProfile(depth=10, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(Twist, '/cmd_vel_hold', lambda m: seen['holds'].append(time.monotonic()), 50)

    def on_cancel(request, response):
        seen['cancels'].append(time.monotonic())
        return response
    node.create_service(CancelGoal, '/navigate_to_pose/_action/cancel_goal', on_cancel)

    def wait(predicate, what, timeout_s=25.0, each=lambda: None):
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            each()
            rclpy.spin_once(node, timeout_sec=0.05)
            if predicate():
                return
        raise AssertionError(f"timed out waiting for {what}; {seen['statuses']}")

    try:
        body(node, seen, wait)
    finally:
        watchdog.send_signal(signal.SIGINT)
        try:
            watchdog.wait(timeout=15)
        finally:
            if watchdog.poll() is None:
                watchdog.kill()
        node.destroy_node()
        rclpy.try_shutdown()


def test_a_pose_jump_restarts_perception_and_cancels_the_goal(tmp_path, ros_env):
    def body(node, seen, wait):
        statuses = seen['statuses']
        wait(lambda: any(s.startswith('restarting: pose jumped') for s in statuses), 'the jump')
        wait(lambda: statuses.count('healthy') == 2, 'perception to come back')
        assert len(seen['cancels']) == 1
    run_pose_test(tmp_path, ros_env, ['--jump-after', '6'], body)
    assert (tmp_path / 'runs').read_text().splitlines() == ['run', 'run']


def test_a_correction_is_not_an_odometry_failure(tmp_path, ros_env):
    def body(node, seen, wait):
        statuses = seen['statuses']
        wait(lambda: 'healthy' in statuses, 'healthy')
        end = time.monotonic() + 5.0   # five 2 m Corrections
        wait(lambda: time.monotonic() > end, 'the Corrections', 10.0)
        assert statuses[-1] == 'healthy', statuses
        assert not seen['cancels']
    run_pose_test(tmp_path, ros_env, ['--corrections'], body)
    assert (tmp_path / 'runs').read_text().splitlines() == ['run']


def test_driving_without_motion_is_latched_until_the_reset_service(tmp_path, ros_env):
    def body(node, seen, wait):
        statuses = seen['statuses']
        mux = node.create_publisher(TwistStamped, '/cmd_vel_mux', 10)
        nav = node.create_publisher(Twist, '/cmd_vel', 10)
        reset = node.create_client(Trigger, '/perception/reset')
        stamped, twist = TwistStamped(), Twist()
        stamped.twist.linear.x = twist.linear.x = 0.115

        def drive():
            mux.publish(stamped)
            nav.publish(twist)
        wait(lambda: 'healthy' in statuses, 'healthy')
        wait(lambda: any(s.startswith('latched: no motion') for s in statuses), 'the latch', 10.0, drive)
        before = len(seen['holds'])
        end = time.monotonic() + 1.5   # the command is gone; still held
        wait(lambda: time.monotonic() > end, 'a pause', 5.0)
        assert statuses[-1].startswith('latched')
        assert len(seen['holds']) - before > 15
        assert len(seen['cancels']) == 1
        assert reset.wait_for_service(timeout_sec=5.0)
        future = reset.call_async(Trigger.Request())
        wait(future.done, 'the reset')
        assert future.result().success
        wait(lambda: statuses[-1] == 'healthy', 'healthy after the reset')
    run_pose_test(tmp_path, ros_env, [], body)
