#!/usr/bin/env python3
"""Drive a list of Goals, one after another, each sent when the one before arrived.

  ros2 run rc_hardware_control send_route.py 1.5 0  3 0.5        metres ahead, left
  ros2 run rc_hardware_control send_route.py --dry-run 1.5 0  3 0.5
  ros2 run rc_hardware_control send_route.py --frame odom 2 0  4 1

Points are in base_footprint as the car stands at the start (fixed on the ground
from then on), or in odom. Anything but an arrival ends the route; no Goal is
skipped or resent. The relay itself refuses the next Goal after a stop,
perception loss or another Goal, also between two legs. The first Goal replaces
any Goal being driven.

Ctrl+C, a lost terminal, a leg that takes too long or a relay that stops
answering calls /goal_relay/stop. This is not a substitute for a STOP button:
it cannot stop the car if this process is killed or the relay is gone.

Exit status: 0 every Goal arrived, 1 the route ended early, 2 nothing was sent,
3 the stop was NOT confirmed (the car may be driving).
"""
import argparse
import math
import signal
import sys
import time

import rclpy
import tf2_ros
from rc_car_interfaces.srv import SendGoal
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String
from std_srvs.srv import Trigger

from rc_hardware_control.goal_relay_policy import yaw_of

MIN_LEG_M = 0.7     # the Arrival tolerance is 0.44 m: a shorter leg may arrive without driving
MAX_LEG_M = 4.0     # the planner's map is 10 m square around the car
MAX_TURN_DEG = 100  # the car plans forward only: a point behind it is a loop
ANSWER_TIMEOUT_S = 10.0   # the relay gives Nav2 5 s


class RouteEnded(Exception):
    """The route is over and no Goal of ours is being driven."""


class MustStop(Exception):
    """The route is over and the car may be driving."""


def problem(car, points):
    """Why this route is not one to drive, or None. car is (x, y, yaw), points in the same frame."""
    x, y, heading = car
    for i, (px, py) in enumerate(points, 1):
        length = math.hypot(px - x, py - y)
        if not MIN_LEG_M <= length <= MAX_LEG_M:
            return f'leg {i} is {length:.2f} m; a leg must be {MIN_LEG_M} to {MAX_LEG_M} m'
        bearing = math.atan2(py - y, px - x)
        turn = abs(math.degrees(math.remainder(bearing - heading, math.tau)))
        if turn > MAX_TURN_DEG:
            return f'leg {i} turns {turn:.0f} deg; the car drives forward only (at most {MAX_TURN_DEG})'
        x, y, heading = px, py, bearing
    return None


def to_odom(car, points):
    x, y, yaw = car
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in points]


class Route:
    def __init__(self, node):
        self.node = node
        self.go = node.create_client(SendGoal, '/goal_relay/go')
        self.stop_client = node.create_client(Trigger, '/goal_relay/stop')
        self.pending = None    # a go call not answered yet
        self.may_drive = False
        self._statuses = []
        node.create_subscription(
            String, '/goal_relay/status', lambda m: self._statuses.append(m.data),
            QoSProfile(depth=20, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
        self._buffer = tf2_ros.Buffer()
        self._listener = tf2_ros.TransformListener(self._buffer, node)

    def _until(self, predicate, timeout_s):
        end = time.monotonic() + timeout_s
        while not predicate():
            if time.monotonic() >= end:
                return False
            rclpy.spin_once(self.node, timeout_sec=0.05)
        return True

    def find_relay(self, timeout_s):
        # The status publisher too: an arrival before we are matched to it is not seen.
        return self._until(lambda: self.go.service_is_ready() and self.stop_client.service_is_ready()
                           and self.node.count_publishers('/goal_relay/status') > 0, timeout_s)

    def car(self, timeout_s):
        """(x, y, yaw) in odom, or None."""
        if not self._until(lambda: self._buffer.can_transform('odom', 'base_footprint', Time()), timeout_s):
            return None
        t = self._buffer.lookup_transform('odom', 'base_footprint', Time()).transform
        r = t.rotation
        return t.translation.x, t.translation.y, yaw_of(r.x, r.y, r.z, r.w)

    def send(self, x, y, after):
        """The accepted Goal's id."""
        request = SendGoal.Request(after=after)
        request.goal.header.frame_id = 'odom'
        request.goal.pose.position.x, request.goal.pose.position.y = x, y
        request.goal.pose.orientation.w = 1.0
        self._until(lambda: False, 0.1)   # take in old statuses, then forget them
        self._statuses.clear()
        self.may_drive = True
        self.pending = self.go.call_async(request)
        if not self._until(self.pending.done, ANSWER_TIMEOUT_S):
            raise MustStop('the relay did not answer')
        response, self.pending = self.pending.result(), None
        say(f'  {response.message}')
        if not response.accepted:
            self.may_drive = False
            raise RouteEnded(response.message)
        self._accepted = response.message
        return response.id

    def wait_arrival(self, timeout_s):
        end = time.monotonic() + timeout_s
        unsure = None  # when an arrival came that may be the replaced Goal's
        ours = False   # statuses before our own 'accepted' belong to the Goal it replaced
        while True:
            while self._statuses:
                status = self._statuses.pop(0)
                value = status.split(':')[0]
                if not ours:
                    ours = status == self._accepted
                    if value == 'arrived':
                        unsure = unsure or time.monotonic()
                    continue
                if value == 'rejected' and status != 'rejected: no path to the Goal':
                    continue   # someone else's Goal was turned down; ours goes on
                say(f'  {status}')
                self.may_drive = False
                if value == 'arrived':
                    return
                if value == 'accepted':
                    raise RouteEnded('another Goal took over')
                raise RouteEnded(status)
            # Our 'accepted' was published before the relay answered us, so it is
            # here within a second, or the arrival after it took its place.
            if unsure and not ours and time.monotonic() - unsure > 1.0:
                say('  arrived')
                self.may_drive = False
                return
            if not self.stop_client.service_is_ready():
                raise MustStop('the relay is gone')
            if time.monotonic() >= end:
                raise MustStop(f'no arrival in {timeout_s:g} s')
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def stop(self):
        """Stop the car; whether the relay confirmed it."""
        def call():
            future = self.stop_client.call_async(Trigger.Request())
            return self._until(future.done, 3.0) and future.result().success
        confirmed = call()
        if self.pending is not None:
            # The relay may take the Goal after the stop: stop again once it has.
            self._until(self.pending.done, ANSWER_TIMEOUT_S)
            confirmed = call()
        return confirmed


def say(text):
    try:
        print(text, flush=True)
    except OSError:
        pass   # the terminal is gone; stopping the car matters more


def finite(text):
    value = float(text)
    if not math.isfinite(value):
        raise argparse.ArgumentTypeError(f'{text} is not a finite number')
    return value


def positive(text):
    value = finite(text)
    if value <= 0:
        raise argparse.ArgumentTypeError(f'{text} is not above zero')
    return value


def interrupt(*_):
    raise KeyboardInterrupt


def drive(route, points, leg_timeout_s):
    after = ''
    for i, (x, y) in enumerate(points, 1):
        say(f'{i}/{len(points)}: ({x:.2f}, {y:.2f}) in odom')
        after = route.send(x, y, after)
        route.wait_arrival(leg_timeout_s)


def main():
    parser = argparse.ArgumentParser(description='Drive a list of Goals, one after another.')
    parser.add_argument('xy', type=finite, nargs='+', help='x y pairs, metres')
    parser.add_argument('--frame', default='base_footprint', choices=['base_footprint', 'odom'])
    parser.add_argument('--leg-timeout', type=positive, default=60.0)
    parser.add_argument('--find-timeout', type=positive, default=5.0)
    parser.add_argument('--dry-run', action='store_true', help='check and print the route, send nothing')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if len(args.xy) % 2:
        parser.error('the points need an x and a y each')
    points = list(zip(args.xy[::2], args.xy[1::2]))

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, interrupt)
    node = rclpy.create_node('send_route')
    route = Route(node)
    try:
        if not route.find_relay(args.find_timeout):
            say('not sent: the goal relay is not there (is the full launch up?)')
            return 2
        car = route.car(args.find_timeout)
        if car is None:
            say('not sent: no transform from odom to base_footprint')
            return 2
        if args.frame == 'base_footprint':
            points = to_odom(car, points)
        reason = problem(car, points)
        if reason is not None:
            say(f'not sent: {reason}')
            return 2
        if args.dry_run:
            for i, (x, y) in enumerate(points, 1):
                say(f'{i}/{len(points)}: ({x:.2f}, {y:.2f}) in odom')
            say('dry run: nothing sent')
            return 0
        drive(route, points, args.leg_timeout)
        say('route done')
        return 0
    except RouteEnded as e:
        say(f'route ended: {e}')
        return 1
    except (MustStop, KeyboardInterrupt) as e:
        for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(s, signal.SIG_IGN)   # nothing interrupts the stop
        reason = str(e) or 'interrupted'
        if not route.may_drive:
            say(f'route ended: {reason}; no Goal was being driven')
            return 1
        if route.stop():
            say(f'route ended: {reason}; stopped')
            return 1
        say(f'route ended: {reason}; STOP NOT CONFIRMED, the car may be driving')
        return 3
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
