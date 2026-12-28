#!/usr/bin/env python3
"""Stand-in for the L2 bring-up in test_perception_watchdog_node.py.

Publishes the three streams the watchdog watches (the L2 cloud, its IMU and
the LIO odometry on /odom) at 30 Hz. With --stall-after, its first run goes
silent after that many seconds while staying alive and ignoring SIGINT, like a
driver stuck on a dead link. With --silent-runs N, its first N runs never
publish. With --jump-after, the first run's pose steps 5 m (an odometry
failure). With --corrections, map -> odom jumps 2 m every second on /tf, as
loop closure's Corrections do; the watchdog must not count those. Each run
appends a line to --runs-file: 'run' and the name:=value arguments it was given.
"""
import argparse
import pathlib
import signal
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu, PointCloud2
from tf2_msgs.msg import TFMessage


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--runs-file', required=True)
    parser.add_argument('--stall-after', type=float)
    parser.add_argument('--silent-runs', type=int, default=0)
    parser.add_argument('--jump-after', type=float)   # first run only: the pose steps 5 m
    parser.add_argument('--corrections', action='store_true')
    args, ros_args = parser.parse_known_args()

    runs = pathlib.Path(args.runs_file)
    run_index = len(runs.read_text().splitlines()) if runs.exists() else 0
    launch_arguments = [a for a in ros_args if ':=' in a and not a.startswith('__')]
    with runs.open('a') as f:
        f.write(' '.join(['run', *launch_arguments]) + '\n')
    silent = run_index < args.silent_runs
    stalls = run_index == 0 and args.stall_after is not None

    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    node = rclpy.create_node('fake_perception')
    cloud = node.create_publisher(PointCloud2, '/unilidar/cloud_corrected', 10)
    imu = node.create_publisher(Imu, '/unilidar/imu', 10)
    odometry = node.create_publisher(Odometry, '/odom', 10)
    tf = node.create_publisher(TFMessage, '/tf', 10)

    began = time.monotonic()
    tick = 0
    while True:
        if not silent and not (stalls and time.monotonic() - began >= args.stall_after):
            cloud.publish(PointCloud2())
            imu.publish(Imu())
            msg = Odometry()
            msg.header.stamp = node.get_clock().now().to_msg()
            if run_index == 0 and args.jump_after is not None and time.monotonic() - began >= args.jump_after:
                msg.pose.pose.position.x = 5.0
            odometry.publish(msg)
            if args.corrections and tick % 30 == 0:
                correction = TransformStamped()
                correction.header.stamp = msg.header.stamp
                correction.header.frame_id, correction.child_frame_id = 'map', 'odom'
                correction.transform.translation.x = 2.0 * (tick // 30 % 2)
                correction.transform.rotation.w = 1.0
                tf.publish(TFMessage(transforms=[correction]))
        tick += 1
        time.sleep(1.0 / 30.0)


if __name__ == '__main__':
    main()
