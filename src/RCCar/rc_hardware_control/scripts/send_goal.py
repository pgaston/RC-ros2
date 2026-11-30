#!/usr/bin/env python3
"""Send one Goal through the goal relay's service and say what became of it.

  ros2 run rc_hardware_control send_goal.py 1.2           1.2 m ahead of the car
  ros2 run rc_hardware_control send_goal.py 2 0.5 --frame odom

A Goal published once on /goal_pose can be lost without an answer (#30); the
service always answers. This never sends again by itself: a repeated Goal
replaces the one being driven.

Exit status: 0 accepted, 1 not accepted, 2 nothing was sent (bad arguments, or
the relay is not there), 3 no answer (the Goal may be driving; look at /goal_relay/status).
"""
import argparse
import math
import sys
import time

import rclpy
from rc_car_interfaces.srv import SendGoal
from rclpy.utilities import remove_ros_args


def finite(text):
    value = float(text)
    if not math.isfinite(value):
        raise argparse.ArgumentTypeError(f'{text} is not a finite number')
    return value


def main():
    parser = argparse.ArgumentParser(description='Send one Goal to the goal relay.')
    parser.add_argument('x', type=finite, help='metres, forward in base_footprint')
    parser.add_argument('y', type=finite, nargs='?', default=0.0, help='metres, left in base_footprint')
    parser.add_argument('--frame', default='base_footprint')
    parser.add_argument('--service', default='/goal_relay/go')
    parser.add_argument('--find-timeout', type=float, default=5.0)
    parser.add_argument('--timeout', type=float, default=10.0)
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = rclpy.create_node('send_goal')
    try:
        client = node.create_client(SendGoal, args.service)
        if not client.wait_for_service(timeout_sec=args.find_timeout):
            print(f'not sent: {args.service} is not there (is the full launch up?)')
            return 2
        request = SendGoal.Request()
        request.goal.header.frame_id = args.frame
        request.goal.pose.position.x = args.x
        request.goal.pose.position.y = args.y
        request.goal.pose.orientation.w = 1.0
        future = client.call_async(request)
        end = time.monotonic() + args.timeout
        while not future.done() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not future.done():
            print('no answer: the Goal may be driving; look at /goal_relay/status before sending again')
            return 3
        response = future.result()
        print(response.message)
        return 0 if response.accepted else 1
    except KeyboardInterrupt:
        print('interrupted: if the Goal was sent it may be driving; this does not stop it')
        return 3
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
