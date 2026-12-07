"""Preemption against the real bt_navigator and the car's behaviour tree (#33).

Only the planner and the Path follower are fakes. The fake Nav2 in
test_goal_relay_node.py cannot show this: bt_navigator ends a pending Goal
along with the one being cancelled (SimpleActionServer::terminate_all).
"""
import os
import pathlib
import random
import signal
import subprocess
import sys
import threading
import time

import pytest
import yaml

rclpy = pytest.importorskip('rclpy')
from geometry_msgs.msg import PoseStamped, TransformStamped  # noqa: E402
from nav2_msgs.action import BackUp, ComputePathToPose, FollowPath, Wait  # noqa: E402
from nav_msgs.msg import OccupancyGrid, Odometry, Path  # noqa: E402
from lifecycle_msgs.srv import ChangeState  # noqa: E402
from rclpy.action import ActionServer, CancelResponse  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.qos import QoSDurabilityPolicy, QoSProfile  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from tf2_ros import TransformBroadcaster  # noqa: E402

PACKAGE_ROOT = pathlib.Path(__file__).resolve().parents[1]
RELAY = pathlib.Path(os.environ.get('RELAY_UNDER_TEST', PACKAGE_ROOT / 'scripts' / 'goal_pose_relay.py'))
BT_NAVIGATOR = pathlib.Path('/opt/ros/humble/lib/nav2_bt_navigator/bt_navigator')
pytestmark = pytest.mark.skipif(not BT_NAVIGATOR.exists(), reason='needs nav2_bt_navigator')
LATCHED = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


def wait_until(predicate, timeout_s, what):
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        if predicate():
            return
        time.sleep(0.01)
    raise AssertionError(f'timed out waiting for {what}')


class World:
    def __init__(self):
        self.node = rclpy.create_node('goal_relay_real_nav2_test')
        self.statuses = []
        self.following = []      # x of the end of each path the Path follower was given
        self.arrive_at = None    # the follower succeeds on a path that ends at this x
        self.plan_time_s = 0.02
        self._latest = 0
        self._lock = threading.Lock()
        self._stopped = False
        group = ReentrantCallbackGroup()
        n = self.node
        n.create_subscription(String, '/goal_relay/status', lambda m: self.statuses.append(m.data), 50)
        self._tf = TransformBroadcaster(n)
        self._odom = n.create_publisher(Odometry, '/visual_slam/tracking/odometry', 10)
        self._grid = n.create_publisher(OccupancyGrid, '/nvblox_node/static_occupancy_grid', 10)
        self._perception = n.create_publisher(String, '/perception/status', LATCHED)
        self.goal = n.create_publisher(PoseStamped, '/goal_pose', 10)
        self.stop = n.create_publisher(String, '/goal_relay/cancel', 10)
        self._perception.publish(String(data='healthy'))
        n.create_timer(0.033, self._tick)
        kw = {'cancel_callback': lambda _h: CancelResponse.ACCEPT, 'callback_group': group}
        self._servers = [
            ActionServer(n, ComputePathToPose, 'compute_path_to_pose', self._plan, **kw),
            ActionServer(n, FollowPath, 'follow_path', self._follow, callback_group=group,
                         cancel_callback=self._on_follow_cancel),
            ActionServer(n, Wait, 'wait', self._other(Wait), **kw),
            ActionServer(n, BackUp, 'backup', self._other(BackUp), **kw)]
        self._executor = MultiThreadedExecutor(num_threads=12)
        self._executor.add_node(n)
        threading.Thread(target=self._executor.spin, daemon=True).start()

    def _tick(self):
        t = TransformStamped()
        t.header.stamp = self.node.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = 'odom', 'base_footprint'
        t.transform.rotation.w = 1.0
        # map -> odom as loop closure publishes it: Goals are in map (ADR-0002),
        # and bt_navigator turns them into its own global frame, odom.
        m = TransformStamped()
        m.header.stamp = t.header.stamp
        m.header.frame_id, m.child_frame_id = 'map', 'odom'
        m.transform.rotation.w = 1.0
        self._tf.sendTransform([m, t])
        odom = Odometry()
        odom.header = t.header
        odom.child_frame_id = 'base_footprint'
        self._odom.publish(odom)
        self._grid.publish(OccupancyGrid())

    def _plan(self, handle):
        time.sleep(self.plan_time_s)
        result = ComputePathToPose.Result()
        if handle.is_cancel_requested:
            handle.canceled()
            return result
        result.path = Path()
        result.path.header.frame_id = 'odom'
        result.path.poses = [PoseStamped(), handle.request.goal]
        handle.succeed()
        return result

    def _on_follow_cancel(self, _handle):
        # bt_navigator waits for this while it ends a cancelled Goal. A slow
        # answer, as on the loaded car, is when a new Goal used to be lost.
        time.sleep(0.05)
        return CancelResponse.ACCEPT

    def _follow(self, handle):
        end = handle.request.path.poses[-1].pose.position.x
        with self._lock:
            self._latest += 1
            mine = self._latest
            self.following.append(end)
        while not self._stopped:
            if handle.is_cancel_requested:
                handle.canceled()
                return FollowPath.Result()
            if mine != self._latest:
                handle.abort()
                return FollowPath.Result()
            if self.arrive_at == end:
                handle.succeed()
                return FollowPath.Result()
            time.sleep(0.005)
        handle.abort()
        return FollowPath.Result()

    @staticmethod
    def _other(action):
        def execute(handle):
            handle.succeed()
            return action.Result()
        return execute

    def send(self, x):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.pose.position.x = float(x)
        self.goal.publish(msg)

    def accepted(self, x):
        return any(s.startswith(f'accepted: going to ({x:.2f},') for s in self.statuses)

    def close(self):
        self._stopped = True
        time.sleep(0.1)
        self._executor.shutdown(timeout_sec=2.0)
        self.node.destroy_node()


def end(process):
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()


@pytest.fixture
def world(tmp_path):
    os.environ['ROS_DOMAIN_ID'] = str(100 + (os.getpid() + 50) % 100)
    rclpy.init()
    w = World()
    processes = []
    try:
        params = yaml.safe_load((PACKAGE_ROOT / 'config/my_custom_nav2_params.yaml').read_text())
        nav = {'bt_navigator': params['bt_navigator']}
        tree = str(PACKAGE_ROOT / 'behavior_trees/navigate_to_pose_car_like.xml')
        for name in ('default_nav_to_pose_bt_xml', 'default_nav_through_poses_bt_xml'):
            nav['bt_navigator']['ros__parameters'][name] = tree
        file = tmp_path / 'nav.yaml'
        file.write_text(yaml.safe_dump(nav))
        processes.append(subprocess.Popen([
            str(BT_NAVIGATOR), '--ros-args', '--params-file', str(file),
            '-r', 'goal_pose:=/goal_pose_unused']))   # as the full launch does (#29)
        env = {**os.environ, 'PYTHONPATH': f"{PACKAGE_ROOT}{os.pathsep}{os.environ.get('PYTHONPATH', '')}"}
        processes.append(subprocess.Popen([sys.executable, str(RELAY)], env=env))
        change = w.node.create_client(ChangeState, '/bt_navigator/change_state')
        assert change.wait_for_service(timeout_sec=20)
        for transition in (1, 3):   # configure, activate
            request = ChangeState.Request()
            request.transition.id = transition
            future = change.call_async(request)
            wait_until(future.done, 20, 'bt_navigator to change state')
            assert future.result().success
        wait_until(lambda: w.goal.get_subscription_count() >= 1 and w.stop.get_subscription_count() >= 1
                   and w.node.count_publishers('/goal_relay/status') >= 1
                   and w.node.count_subscribers('/navigate_to_pose/_action/feedback') > 0,
                   20, 'the relay')
        time.sleep(2.0)
        yield w
    finally:
        for p in processes:
            end(p)
        w.close()
        rclpy.try_shutdown()


def test_the_new_goal_survives_preemption_and_the_car_follows_it(world):
    rng = random.Random(1)
    world.send(1)
    wait_until(lambda: 1.0 in world.following, 5, 'the first path')
    for x in range(2, 32):
        time.sleep(rng.uniform(0.0, 0.3))
        world.statuses.clear()
        world.send(x)
        wait_until(lambda: float(x) in world.following, 5, f'the path to Goal {x}')
        time.sleep(0.15)
        # Only the last: the status topic keeps one message, so 'aborted' can be missed.
        assert world.statuses[-1].startswith(f'accepted: going to ({x:.2f},'), (x, world.statuses)


def test_the_last_of_several_quick_goals_is_the_one_followed(world):
    for start in range(1, 60, 6):
        world.statuses.clear()
        for x in range(start, start + 5):
            world.send(x)
            time.sleep(0.005)
        last = float(start + 4)
        wait_until(lambda: last in world.following, 5, f'the path to Goal {last}')
        time.sleep(0.2)
        assert world.accepted(last) and world.statuses[-1].startswith('accepted'), world.statuses


def test_reaching_the_old_goal_is_not_arriving_at_the_new_one(world):
    for x in range(1, 20, 2):
        world.send(x)
        wait_until(lambda: float(x) in world.following, 5, 'the first path')
        time.sleep(0.2)
        world.statuses.clear()
        world.plan_time_s = 0.3
        world.send(x + 1)
        world.arrive_at = float(x)     # the car reaches the old Goal as the new one is asked for
        wait_until(lambda: world.accepted(x + 1), 5, 'the second Goal')
        time.sleep(0.6)
        arrived = [s for s in world.statuses if s.startswith('arrived')]
        assert not arrived, f'Goal {x + 1} reported {arrived} though the car reached Goal {x}'
        world.plan_time_s = 0.02
        world.stop.publish(String(data='stop'))
        time.sleep(0.3)
        world.arrive_at = None


def test_stop_during_preemption_leaves_nothing_running(world):
    for x in range(1, 20, 2):
        world.send(x)
        wait_until(lambda: float(x) in world.following, 5, 'the first path')
        world.send(x + 1)
        time.sleep(0.004 * (x % 10))
        world.stop.publish(String(data='stop'))
        time.sleep(0.4)
        count = len(world.following)
        time.sleep(1.2)                # longer than the 1 Hz replan
        assert len(world.following) == count, 'the Path follower was still being sent paths after STOP'
