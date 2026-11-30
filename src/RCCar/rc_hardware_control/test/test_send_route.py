"""send_route.py and the relay's `after` condition, against the fake Nav2 of test_goal_relay_node."""
import importlib.util
import math
import os
import signal
import subprocess
import sys
import time

import pytest

pytest.importorskip('rclpy')
from rc_car_interfaces.srv import SendGoal  # noqa: E402
from test_goal_relay_node import (  # noqa: E402,F401
    PACKAGE_ROOT, answer, harness, relay, ros, wait_until)

SCRIPT = PACKAGE_ROOT / 'scripts' / 'send_route.py'
spec = importlib.util.spec_from_file_location('send_route', SCRIPT)
send_route = importlib.util.module_from_spec(spec)
spec.loader.exec_module(send_route)
BROKEN = 'rejected: the route is broken'


@pytest.fixture
def route():
    """Start send_route.py with these arguments; killed at the end of the test."""
    started = []

    def start(*args):
        env = {**os.environ, 'PYTHONPATH': f"{PACKAGE_ROOT}{os.pathsep}{os.environ.get('PYTHONPATH', '')}"}
        p = subprocess.Popen([sys.executable, str(SCRIPT), *args], env=env, text=True,
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        started.append(p)
        return p
    yield start
    for p in started:
        p.kill()
        p.wait()


def end(process, timeout_s=25):
    text = process.communicate(timeout=timeout_s)[0]
    return process.returncode, text


def arrive(h, index):
    wait_until(lambda: len(h.nav.goals) > index, 15.0, f'goal {index} at Nav2')
    wait_until(lambda: sum(s.startswith('accepted') for s in h.statuses) > index, 5.0, 'accepted')
    h.nav.finish(index, 'succeed')


def driving(h, count=1):
    wait_until(lambda: sum(s.startswith('accepted') for s in h.statuses) >= count, 15.0, 'accepted')
    time.sleep(0.3)


def go_after(h, x, after):
    request = SendGoal.Request(after=after)
    request.goal.header.frame_id = 'odom'
    request.goal.pose.position.x = x
    return h.go_client.call_async(request)


def first_arrived(h):
    """Drive one Goal to arrival; its id."""
    future = h.go(1.0, 0.0)
    assert answer(future)[0] and future.result().id
    h.nav.finish(0, 'succeed')
    wait_until(lambda: any(s.startswith('arrived') for s in h.statuses), 5.0, 'arrived')
    return future.result().id


# the relay's condition

def test_after_an_arrival_the_next_goal_is_accepted_with_its_own_id(harness, relay):
    harness.ready()
    first = first_arrived(harness)
    future = go_after(harness, 2.0, first)
    assert answer(future)[0]
    assert future.result().id not in ('', first)


def test_after_a_goal_still_being_driven_is_refused_and_does_not_replace_it(harness, relay):
    harness.ready()
    future = harness.go(1.0, 0.0)
    assert answer(future)[0]
    accepted, message = answer(go_after(harness, 2.0, future.result().id))
    assert not accepted and message.startswith(BROKEN)
    time.sleep(0.3)
    assert len(harness.nav.goals) == 1 and harness.nav.cancelled == []


def test_after_an_unknown_goal_is_refused(harness, relay):
    harness.ready()
    assert answer(go_after(harness, 2.0, 'nonsense'))[1].startswith(BROKEN)
    assert harness.nav.goals == []


@pytest.mark.parametrize('breaker', ['stop', 'cancel', 'perception', 'other goal'])
def test_after_is_refused_when_something_came_between(harness, relay, breaker):
    harness.ready()
    first = first_arrived(harness)
    if breaker == 'stop':
        harness.stop()
    elif breaker == 'cancel':
        harness.cancel()
    elif breaker == 'perception':
        harness.perception('restarting: pose')
        time.sleep(0.3)
        harness.perception('healthy')
    else:
        harness.go(0.0, 2.0)
        wait_until(lambda: len(harness.nav.goals) == 2, 5.0, 'the other goal')
        harness.nav.finish(1, 'succeed')
    time.sleep(0.5)
    sent = len(harness.nav.goals)
    accepted, message = answer(go_after(harness, 2.0, first))
    assert not accepted and message.startswith(BROKEN)
    assert len(harness.nav.goals) == sent


def test_after_is_refused_when_perception_was_lost_while_driving_though_it_arrived(harness, relay):
    harness.ready()
    future = harness.go(1.0, 0.0)
    assert answer(future)[0]
    harness.perception('restarting: pose')
    time.sleep(0.3)
    harness.perception('healthy')
    time.sleep(0.3)
    harness.nav.finish(0, 'succeed')
    wait_until(lambda: harness.statuses[-1].startswith('arrived'), 5.0, 'arrived')
    assert answer(go_after(harness, 2.0, future.result().id))[1].startswith(BROKEN)


def test_after_a_goal_that_did_not_arrive_is_refused(harness, relay):
    harness.ready()
    future = harness.go(1.0, 0.0)
    assert answer(future)[0]
    harness.plan()
    time.sleep(0.2)
    harness.nav.finish(0, 'abort')
    wait_until(lambda: harness.statuses[-1].startswith('aborted'), 5.0, 'aborted')
    assert answer(go_after(harness, 2.0, future.result().id))[1].startswith(BROKEN)


# the script

def test_a_route_sends_each_goal_once_after_the_one_before_arrived(harness, relay, route):
    harness.ready(1.0, 1.0, math.pi / 2)   # ahead of the car is +y, left is -x
    p = route('1', '0', '2', '1', '3', '1')
    for i in range(3):
        driving(harness, i + 1)
        assert len(harness.nav.goals) == i + 1
        arrive(harness, i)
    code, text = end(p)
    assert code == 0 and text.endswith('route done\n'), text
    where = [(g.pose.pose.position.x, g.pose.pose.position.y) for g in harness.nav.goals]
    assert where == [pytest.approx(w) for w in [(1, 2), (0, 3), (0, 4)]]
    assert harness.nav.cancelled == []


def test_odom_points_are_used_as_they_are(harness, relay, route):
    harness.ready(1.0, 1.0, 0.0)
    p = route('--frame', 'odom', '3', '1')
    arrive(harness, 0)
    assert end(p)[0] == 0
    assert harness.nav.goals[0].pose.pose.position.x == pytest.approx(3.0)


def test_goals_that_arrive_at_once_still_complete_the_route(harness, relay, route):
    harness.ready()
    for i in range(3):
        harness.nav.finish(i, 'succeed')
    code, text = end(route('1', '0', '2', '0', '3', '0'))
    assert code == 0, text
    assert len(harness.nav.goals) == 3


@pytest.mark.parametrize('plan, recoveries, said', [
    (True, 0, 'aborted: Nav2'), (True, 3, 'stuck'), (False, 0, 'rejected: no path')])
def test_a_leg_that_fails_ends_the_route(harness, relay, route, plan, recoveries, said):
    harness.ready()
    p = route('1', '0', '2', '0')
    driving(harness)
    if plan:
        harness.plan()
        time.sleep(0.2)
    harness.nav.finish(0, 'abort', recoveries)
    code, text = end(p)
    assert code == 1 and f'route ended: {said}' in text, text
    time.sleep(0.5)
    assert len(harness.nav.goals) == 1


def test_a_rejected_first_goal_ends_the_route(harness, relay, route):
    harness.ready()
    harness.perception('latched: no motion')
    time.sleep(0.3)
    code, text = end(route('1', '0', '2', '0'))
    assert code == 1 and 'route ended: rejected: perception latched' in text
    assert harness.nav.goals == []


def test_stop_while_driving_ends_the_route(harness, relay, route):
    harness.ready()
    p = route('1', '0', '2', '0')
    driving(harness)
    harness.stop()
    code, text = end(p)
    assert code == 1 and 'cancelled by the operator' in text
    time.sleep(0.5)
    assert len(harness.nav.goals) == 1


def test_another_goal_ends_the_route_and_is_left_running(harness, relay, route):
    harness.ready()
    p = route('1', '0', '2', '0')
    driving(harness)
    harness.click(0.0, 3.0)
    assert end(p)[0] == 1
    time.sleep(0.5)
    assert len(harness.nav.goals) == 2 and harness.nav.cancelled == [0]


def test_someone_elses_rejected_goal_does_not_end_the_route(harness, relay, route):
    harness.ready()
    p = route('1', '0', '2', '0')
    driving(harness)
    harness.click(math.nan, 0.0)
    time.sleep(0.5)
    arrive(harness, 0)
    arrive(harness, 1)
    assert end(p)[0] == 0


def test_a_goal_being_driven_is_replaced_by_the_first(harness, relay, route):
    harness.ready()
    assert answer(harness.go(0.0, 3.0))[0]
    p = route('1', '0')
    arrive(harness, 1)
    assert end(p)[0] == 0


@pytest.mark.parametrize('sig', [signal.SIGINT, signal.SIGTERM, signal.SIGHUP])
def test_an_interrupted_route_stops_the_car(harness, relay, route, sig):
    harness.ready()
    p = route('1', '0', '2', '0')
    driving(harness)
    p.send_signal(sig)
    code, text = end(p)
    assert code == 1 and text.endswith('interrupted; stopped\n'), text
    wait_until(lambda: harness.nav.cancelled == [0], 5.0, 'the goal to be cancelled')


def test_interrupted_before_nav2_answered_the_goal_is_cancelled(harness, relay, route):
    harness.ready()
    harness.nav.answer_delay_s = 1.5
    p = route('1', '0')
    wait_until(lambda: harness.nav.goals, 15.0, 'the goal at Nav2')
    p.send_signal(signal.SIGINT)
    assert end(p)[0] == 1
    wait_until(lambda: harness.nav.cancelled == [0], 5.0, 'the goal to be cancelled')


def test_a_leg_that_takes_too_long_is_stopped(harness, relay, route):
    harness.ready()
    code, text = end(route('--leg-timeout', '1', '1', '0', '2', '0'))
    assert code == 1 and 'no arrival in 1 s; stopped' in text
    wait_until(lambda: harness.nav.cancelled == [0], 5.0, 'the goal to be cancelled')


def test_a_relay_that_dies_is_reported_as_a_stop_not_confirmed(harness, relay, route):
    harness.ready()
    p = route('--leg-timeout', '5', '1', '0')
    driving(harness)
    relay.kill()
    code, text = end(p)
    assert code == 3 and 'STOP NOT CONFIRMED' in text


def test_a_dry_run_sends_nothing(harness, relay, route):
    harness.ready()
    code, text = end(route('--dry-run', '1', '0', '2', '0'))
    assert code == 0 and '(2.00, 0.00)' in text
    assert harness.nav.goals == []


@pytest.mark.parametrize('args', [
    ['1'], ['1', '0', '2'], ['nan', '0'], ['1', 'inf'], ['--leg-timeout', 'nan', '1', '0'],
    ['5', '0'], ['-1', '0'], ['1', '0', '1.2', '0']])
def test_a_route_not_to_drive_is_not_sent(harness, relay, route, args):
    harness.ready()
    assert end(route(*args))[0] == 2
    assert harness.nav.goals == []


def test_without_a_relay_nothing_is_sent(harness, route):
    code, text = end(route('--find-timeout', '1', '1', '0'))
    assert code == 2 and text.startswith('not sent')


class ScriptedNode:
    """Route.wait_arrival against statuses that come one per spin."""

    def __init__(self, monkeypatch, statuses):
        self.route = send_route.Route.__new__(send_route.Route)
        self.route.node, self.route._statuses = None, []
        self.route._accepted, self.route.may_drive = 'accepted: ours', True
        self.route.stop_client = type('Client', (), {'service_is_ready': lambda _s: True})()
        left = list(statuses)

        def spin_once(_node, timeout_sec):
            time.sleep(0.02)
            if left:
                self.route._statuses.append(left.pop(0))
        monkeypatch.setattr(send_route.rclpy, 'spin_once', spin_once)


def test_the_arrival_of_the_replaced_goal_is_not_ours(monkeypatch):
    n = ScriptedNode(monkeypatch, ['arrived: theirs', 'accepted: ours'])
    with pytest.raises(send_route.MustStop):
        n.route.wait_arrival(2.0)
    assert n.route.may_drive


def test_an_arrival_whose_accepted_status_was_lost_counts(monkeypatch):
    n = ScriptedNode(monkeypatch, ['arrived: ours'])
    n.route.wait_arrival(5.0)
    assert not n.route.may_drive


def test_each_goal_follows_on_the_one_before():
    # What makes the relay refuse the next leg after a STOP between two legs.
    calls = []

    class Stub:
        def send(self, x, y, after):
            calls.append((x, after))
            return f'id{len(calls)}'

        def wait_arrival(self, timeout_s):
            pass
    send_route.drive(Stub(), [(1, 0), (2, 0), (3, 0)], 1.0)
    assert calls == [(1, ''), (2, 'id1'), (3, 'id2')]


@pytest.mark.parametrize('confirmed', [True, False])
def test_a_goal_taken_after_the_stop_is_stopped_again(monkeypatch, confirmed):
    # The relay handles the stop first, then admits the Goal that was in flight.
    events = []

    class Pending:
        def done(self):
            if 'stop' in events and 'admitted' not in events:
                events.append('admitted')
            return True

    class Stopped:
        success = True

        def __init__(self):
            self.success = confirmed or events.count('stop') == 1

        def done(self):
            return True

        def result(self):
            return self

    class Client:
        def call_async(self, _request):
            events.append('stop')
            return Stopped()
    route = send_route.Route.__new__(send_route.Route)
    route.node, route.pending, route.stop_client = None, Pending(), Client()
    assert route.stop() == confirmed
    assert events == ['stop', 'admitted', 'stop']


@pytest.mark.parametrize('points, ok', [
    ([(1, 0), (1, 1), (0, 1), (0, 0)], True),     # a square: 90 degree corners
    ([(1, 0), (0, 0)], False),                    # straight back
    ([(4, 0), (8, 0)], True), ([(4.1, 0)], False), ([(1, 0), (1.5, 0)], False)])
def test_which_routes_are_to_drive(points, ok):
    assert (send_route.problem((0, 0, 0), points) is None) == ok
