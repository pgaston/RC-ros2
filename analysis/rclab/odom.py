"""The car's path through a bag: levels the L2's IMU, plays the cloud and IMU to
Point-LIO, and writes derived/<bag>/odom/trajectory.csv, the pose of the L2's IMU
in odom (origin on the floor where the car started, x its heading, z up).

Uses the car's leveling and Point-LIO settings from this checkout, on a ROS
domain of its own."""
import importlib.util
import os
import signal
import subprocess
import time

import numpy as np
from scipy.spatial.transform import Rotation

from . import bag as b
from . import db
from . import geometry as g
from . import rig
from .leveling import LevelingError, level

MAX_SPEED_MPS = 5.0   # as the car's JumpGuard
MAX_GAP_S = 1.0


def parameters():
    """Point-LIO's settings on the car, from perception.launch.py itself."""
    path = rig.REPO / rig.PACKAGE / 'launch' / 'perception.launch.py'
    spec = importlib.util.spec_from_file_location('perception_launch', path)
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    return launch.point_lio_parameters(level_imu=True)


def play(folder, offset, rate, log):
    """[(ns, x, y, z, qx, qy, qz, qw)] from Point-LIO, and the clouds sent."""
    import rclpy
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    from nav_msgs.msg import Odometry
    from rc_hardware_control.imu_leveling import RawImu
    from rc_hardware_control.l2_range import CORRECTED_CLOUD, correct_fields
    from rclpy.qos import QoSProfile
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu, PointCloud2
    from sensor_msgs_py.point_cloud2 import dtype_from_fields

    try:
        share = get_package_share_directory('point_lio')
    except PackageNotFoundError:
        raise SystemExit('Point-LIO is not built here: run analysis/build.sh') from None
    command = ['ros2', 'run', 'point_lio', 'pointlio_mapping', '--ros-args', '--params-file',
               os.path.join(share, 'config', 'unilidar_l2.yaml')]
    for name, value in parameters().items():
        command += ['-p', f'{name}:={str(value).lower() if isinstance(value, bool) else value}']
    rclpy.init()
    node = rclpy.create_node('rclab_player')
    poses = []

    def on_odometry(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        poses.append((m.header.stamp.sec * 10**9 + m.header.stamp.nanosec,
                      p.x, p.y, p.z, q.x, q.y, q.z, q.w))

    node.create_subscription(Odometry, '/aft_mapped_to_init', on_odometry, QoSProfile(depth=1000))
    imu = node.create_publisher(Imu, '/unilidar/imu_leveled', QoSProfile(depth=2000))
    cloud = node.create_publisher(PointCloud2, CORRECTED_CLOUD, QoSProfile(depth=20))
    process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    sent = 0
    try:
        deadline = time.monotonic() + 20
        while not (imu.get_subscription_count() and cloud.get_subscription_count()):
            if process.poll() is not None or time.monotonic() > deadline:
                raise SystemExit('Point-LIO did not start; see point_lio.log')
            rclpy.spin_once(node, timeout_sec=0.1)
        time.sleep(0.5)
        first = begun = None
        shown = 0
        for topic, _, t, data in b.messages(folder, (b.IMU, b.CLOUD), errors=[]):
            if first is None:
                first, begun = t, time.monotonic()
            due = begun + (t - first) / 1e9 / rate
            while True:
                left = due - time.monotonic()
                rclpy.spin_once(node, timeout_sec=max(0.0, min(left, 0.05)))
                if left <= 0:
                    break
            if process.poll() is not None:
                raise SystemExit('Point-LIO stopped part way; see point_lio.log')
            if topic == b.IMU:
                imu.publish(RawImu(data).without(offset))
            else:
                m = deserialize_message(bytes(data), PointCloud2)
                m.data = correct_fields(m.data, dtype_from_fields(m.fields, point_step=m.point_step))
                cloud.publish(m)
                sent += 1
            if (t - first) / 1e9 >= shown + 30:
                shown += 30
                print(f'  {shown} s played, {len(poses)} poses', flush=True)
        idle = time.monotonic()
        count = len(poses)
        while time.monotonic() - idle < 2.0:   # let Point-LIO finish what it holds
            rclpy.spin_once(node, timeout_sec=0.05)
            if len(poses) != count:
                count, idle = len(poses), time.monotonic()
    finally:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
        node.destroy_node()
        rclpy.try_shutdown()
    return poses, sent


def cut_at_jump(ns, xyz):
    """(how many leading poses to trust, why the rest were dropped)"""
    dt = np.diff(ns) / 1e9
    speed = np.linalg.norm(np.diff(xyz, axis=0), axis=1) / np.maximum(dt, 1e-6)
    bad = np.flatnonzero((dt > MAX_GAP_S) | (speed > MAX_SPEED_MPS))
    if not len(bad):
        return len(ns), ''
    i = bad[0]
    why = f'a {dt[i]:.1f} s gap' if dt[i] > MAX_GAP_S else f'a jump at {speed[i]:.0f} m/s'
    return i + 1, f'{why} {(ns[i] - ns[0]) / 1e9:.1f} s in'


def run(root, bag, rate, search_s, no_level):
    folder, out = root / bag, db.derived(root, bag, 'odom')
    _, _, known = db.bag_info(root, bag)
    mount = g.lidar_mount(known)
    leveling, offset = None, (0.0, 0.0, 0.0)
    if mount is None or no_level:
        print(f'  not levelled ({"asked not to" if no_level else "the bag was not made on the car"}): '
              'the floor may slope by the IMU error, about 10 deg on the car')
    else:
        try:
            leveling = level(folder, mount, search_s)
        except LevelingError as e:
            raise SystemExit(f'Cannot level {bag}: {e}.\nThe car must stand still on level floor '
                             f'within the first {search_s:g} s. --search N looks further in, and '
                             '--no-level goes ahead with the raw IMU.')
        offset = leveling['offset']
        mount = g.level_mount(mount, np.array(leveling['normal']), leveling['height_m'])
        print(f"  levelled at {leveling['at_s']} s: IMU {leveling['imu_error_deg']} deg off the floor, "
              f"L2 {leveling['height_m']} m up, {leveling['floor_vs_rig_deg']} deg from the URDF")
        if leveling['floor_vs_rig_deg'] > 3:
            print("  WARNING the floor is over 3 deg from this commit's URDF: is it the right rig for the bag?")
    out.mkdir(parents=True, exist_ok=True)
    with (out / 'point_lio.log').open('w') as log:
        poses, sent = play(folder, offset, rate, log)
    if len(poses) < 10:
        raise SystemExit(f'Point-LIO gave {len(poses)} poses for {sent} clouds; see {out}/point_lio.log')
    poses = sorted({p[0]: p for p in poses}.values())
    ns = np.array([p[0] for p in poses], np.int64)
    rows = np.array([p[1:] for p in poses])
    keep, dropped = cut_at_jump(ns, rows[:, :3])
    ns, rows = ns[:keep], rows[:keep]
    if dropped:
        print(f'  WARNING odometry is not usable after {dropped}; the rest is dropped')

    # Point-LIO's world is level with its origin at the IMU's start: move it to the floor
    # under the car's start, along the car's heading, as the car's OdomFrame does.
    base_imu = (np.eye(4) if mount is None else mount) @ np.linalg.inv(g.T_IMU_LIDAR)
    start = g.from_vector(rows[0]) @ np.linalg.inv(base_imu)
    yaw = np.arctan2(start[1, 0], start[0, 0])
    world_odom = g.transform(Rotation.from_euler('z', yaw), start[:3, 3])
    fix = np.linalg.inv(world_odom)
    with (out / 'trajectory.csv').open('w') as f:
        f.write('stamp_ns,x,y,z,qx,qy,qz,qw\n')
        for n, row in zip(ns, rows):
            f.write(f'{n},' + ','.join(f'{v:.7f}' for v in g.to_vector(fix @ g.from_vector(row))) + '\n')
    xyz = np.loadtxt(out / 'trajectory.csv', delimiter=',', skiprows=1, usecols=(1, 2, 3))
    # Path length over steps of at least 5 cm, so standing jitter does not add up.
    length, last = 0.0, xyz[0]
    for p in xyz:
        if np.linalg.norm(p - last) >= 0.05:
            length, last = length + np.linalg.norm(p - last), p
    summary = {'poses': len(ns), 'clouds': sent, 'path_m': round(length, 2),
               'end_from_start_m': round(float(np.linalg.norm(xyz[-1] - xyz[0])), 2),
               'height_drift_m': round(float(xyz[-1, 2] - xyz[0, 2]), 2),
               'covered_s': round((ns[-1] - ns[0]) / 1e9, 1), 'cut': dropped, 'leveling': leveling}
    db.write_manifest(root, bag, 'odom', summary, {
        **db.rig_inputs(root, known), 'rate': rate,
        'T_base_lidar': None if mount is None else g.to_vector(mount)})
    print(f"  {summary['path_m']} m driven, ends {summary['end_from_start_m']} m from the start "
          f"({len(ns)} poses for {sent} clouds)")
    if len(ns) < 0.9 * sent and not dropped:
        print(f'  WARNING Point-LIO kept up with only {len(ns)} of {sent} clouds: try --rate {rate / 2:g}')
