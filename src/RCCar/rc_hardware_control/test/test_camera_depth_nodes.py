"""camera_depth.py and depth_vs_l2.py through their ROS interface, on a drive through a
simulated room. The stand-in model reads depth off the picture's red channel, which the
simulated camera paints with the true depth, 20% too much: the comparison has to say 20%.

Runs on TensorRT where there is one (the car), so it also tries that; else on ONNX Runtime.
"""
import array
import csv
import json
import os
import pathlib
import signal
import subprocess
import sys
import time

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
onnx = pytest.importorskip('onnx')
from geometry_msgs.msg import TransformStamped  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField  # noqa: E402
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster  # noqa: E402

PACKAGE = pathlib.Path(__file__).resolve().parents[1]
W, H, F = 320, 240, 230.0
TOP = 12.0        # metres at full red
CAMERA = np.array([0.20, 0.0, 0.50])   # in base_footprint, looking straight ahead
LIDAR = np.array([0.18, 0.0, 0.41])    # its axes along base_footprint's
WALL_X, HALF_WIDTH = 6.0, 2.0
START = 1_000


def runtime():
    try:
        import tensorrt  # noqa: F401
        return 'tensorrt'
    except ImportError:
        pytest.importorskip('onnxruntime')
        return 'onnxruntime'


def make_model(folder, wrong_check=False):
    """depth = red * TOP * 1.2, in the exported format."""
    folder.mkdir()
    from onnx import TensorProto, helper, numpy_helper
    weight = np.zeros((1, 3, 1, 1), np.float32)
    weight[0, 0] = TOP * 1.2
    graph = helper.make_graph(
        [helper.make_node('Conv', ['image', 'weight'], ['wide']),
         helper.make_node('Reshape', ['wide', 'shape'], ['depth'])], 'red',
        [helper.make_tensor_value_info('image', TensorProto.FLOAT, [1, 3, H, W])],
        [helper.make_tensor_value_info('depth', TensorProto.FLOAT, [1, H, W])],
        [numpy_helper.from_array(weight, 'weight'), numpy_helper.from_array(np.array([1, H, W]), 'shape')])
    onnx.save(helper.make_model(graph, opset_imports=[helper.make_opsetid('', 17)], ir_version=8),
              str(folder / 'model.onnx'))
    (folder / 'model.json').write_text(json.dumps(
        {'name': 'red', 'input': [W, H], 'f_model_px': F, 'mean': [0.0] * 3, 'std': [1.0] * 3}))
    image = np.random.default_rng(0).uniform(0.1, 1, (1, 3, H, W)).astype(np.float32)
    np.savez(folder / 'check.npz', image=image, depth=image[0, 0] * TOP * (2 if wrong_check else 1.2))


def cast(origin, rays):
    """Distance along each ray to the corridor: floor, two side walls, the end wall and a box."""
    with np.errstate(divide='ignore', invalid='ignore'):
        t = np.stack([(WALL_X - origin[0]) / rays[:, 0], -origin[2] / rays[:, 2],
                      (HALF_WIDTH - origin[1]) / rays[:, 1], (-HALF_WIDTH - origin[1]) / rays[:, 1]])
        t[~(t > 0)] = np.inf
        best = t.min(axis=0)
        low, high = np.array([3.0, 0.2, 0.0]), np.array([3.5, 0.8, 0.8])
        a, b = (low - origin) / rays, (high - origin) / rays
        near, far = np.nanmax(np.minimum(a, b), axis=1), np.nanmin(np.maximum(a, b), axis=1)
        hit = (near < far) & (near > 0) & (near < best)
    best[hit] = near[hit]
    return best


def car_x(t):
    return max(0.0, t - 1.0) * 0.5     # parked for a second, then 0.5 m/s


def stamp(msg, t):
    msg.header.stamp.sec, msg.header.stamp.nanosec = START + int(t), int((t % 1) * 1e9)
    return msg


def picture(t):
    v, u = np.mgrid[0:H, 0:W] + 0.5
    optical = np.stack([(u - W / 2) / F, (v - H / 2) / F, np.ones_like(u)], axis=-1).reshape(-1, 3)
    rays = np.stack([optical[:, 2], -optical[:, 0], -optical[:, 1]], axis=1)   # to x forward, z up
    depth = cast(CAMERA + [car_x(t), 0, 0], rays)     # rays have unit depth, so this is z
    image = np.zeros((H * W, 3), np.uint8)
    image[:, 0] = np.clip(np.round(depth / TOP * 255), 0, 255)
    msg = stamp(Image(width=W, height=H, encoding='rgb8', step=W * 3), t)
    msg.header.frame_id = 'camera_color_optical_frame'
    msg.data = array.array('B', image.tobytes())
    return msg


KIND = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('intensity', '<f4'), ('ring', '<u2'), ('time', '<f4')])


def cloud(t, rng):
    n = 4000
    rays = rng.normal(size=(n, 3))
    rays[:, 0] = abs(rays[:, 0]) + 0.3
    rays /= np.linalg.norm(rays, axis=1)[:, None]
    offset = np.sort(rng.uniform(0, 0.083, n))
    points = np.zeros(n, KIND)
    for part in np.array_split(np.arange(n), 20):    # the car moves while it scans
        origin = LIDAR + [car_x(t + offset[part].mean()), 0, 0]
        xyz = rays[part] * cast(origin, rays[part])[:, None]
        points['x'][part], points['y'][part], points['z'][part] = xyz.T
    points['time'] = offset
    msg = stamp(PointCloud2(height=1, width=n, point_step=KIND.itemsize, row_step=KIND.itemsize * n, is_dense=True), t)
    msg.header.frame_id = 'unilidar_lidar'
    types = {'<f4': PointField.FLOAT32, '<u2': PointField.UINT16}
    msg.fields = [PointField(name=name, offset=KIND.fields[name][1], datatype=types[KIND.fields[name][0].str], count=1)
                  for name in KIND.names]
    msg.data = array.array('B', points.tobytes())
    return msg


def transform(parent, child, xyz, t=0.0, rotation=(0.0, 0.0, 0.0, 1.0)):
    tf = stamp(TransformStamped(), t)
    tf.header.frame_id, tf.child_frame_id = parent, child
    tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = map(float, xyz)
    r = tf.transform.rotation
    r.x, r.y, r.z, r.w = rotation
    return tf


def environment():
    os.environ['ROS_DOMAIN_ID'] = str(100 + os.getpid() % 100)
    return {**os.environ, 'PYTHONUNBUFFERED': '1',
            'PYTHONPATH': f"{PACKAGE}{os.pathsep}{os.environ.get('PYTHONPATH', '')}"}


def start(script, env, **parameters):
    arguments = [a for k, v in parameters.items() for a in ('-p', f'{k}:={v}')]
    return subprocess.Popen([sys.executable, str(PACKAGE / 'scripts' / script), '--ros-args', *arguments],
                            env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


def test_the_comparison_finds_a_known_error_while_driving(tmp_path):
    make_model(tmp_path / 'model')
    # The camera's place comes from a calibration file here: its optical frame in the lidar's.
    (tmp_path / 'rig.json').write_text(json.dumps(
        {'T_lidar_camera': [*(CAMERA - LIDAR), -0.5, 0.5, -0.5, 0.5], 'source': 'test'}))
    env = environment()
    depth = start('camera_depth.py', env, model=tmp_path / 'model', runtime=runtime(), rate_hz=30.0,
                  calibration=tmp_path / 'rig.json')
    compare = start('depth_vs_l2.py', env, output_dir=tmp_path / 'out', name='sim')
    rclpy.init()
    node = rclpy.create_node('camera_depth_test')
    try:
        images = node.create_publisher(Image, '/camera/color/image_raw', qos_profile_sensor_data)
        infos = node.create_publisher(CameraInfo, '/camera/color/camera_info', qos_profile_sensor_data)
        clouds = node.create_publisher(PointCloud2, '/unilidar/cloud', qos_profile_sensor_data)
        fixed, moving = StaticTransformBroadcaster(node), TransformBroadcaster(node)
        fixed.sendTransform(transform('base_footprint', 'unilidar_lidar', LIDAR))
        received = []
        node.create_subscription(Image, '/camera_depth/image', received.append, 10)
        end = time.monotonic() + 300   # an engine may have to be built
        while not (images.get_subscription_count() and infos.get_subscription_count()
                   and clouds.get_subscription_count() and node.count_publishers('/camera_depth/image')):
            assert time.monotonic() < end and depth.poll() is None and compare.poll() is None
            rclpy.spin_once(node, timeout_sec=0.05)
        info = CameraInfo(width=W, height=H, distortion_model='plumb_bob', d=[0.0] * 5,
                          k=[F, 0.0, W / 2, 0.0, F, H / 2, 0.0, 0.0, 1.0])
        rng = np.random.default_rng(1)
        begin = time.monotonic()
        for i in range(12 * 7):     # 7 s: poses and clouds at 12 Hz, pictures at 6
            t = i / 12
            while time.monotonic() - begin < t:
                rclpy.spin_once(node, timeout_sec=0.002)
            moving.sendTransform(transform('odom', 'base_footprint', (car_x(t), 0, 0), t))
            clouds.publish(cloud(t, rng))
            if i % 2 == 0:
                infos.publish(stamp(info, t))
                images.publish(picture(t))
        end = time.monotonic() + 1.5
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert depth.poll() is None and compare.poll() is None
    finally:
        output = []
        for process in (compare, depth):
            process.send_signal(signal.SIGINT)
            try:
                output.append(process.communicate(timeout=15)[0])
            except subprocess.TimeoutExpired:
                process.kill()
                output.append(process.communicate()[0])
        node.destroy_node()
        rclpy.try_shutdown()
        print('\n'.join(output))

    assert received and received[-1].encoding == '32FC1' and (received[-1].width, received[-1].height) == (W, H)
    (folder,) = (tmp_path / 'out').iterdir()
    result = json.loads((folder / 'summary.json').read_text())
    assert result['pictures'] >= 15
    for name in ('0.3-2 m', '2-5 m', '5-10 m', 'obstacles < 5 m'):
        s = result['by_range'][name]
        assert s['points'] > 200, name
        assert s['median_ratio'] == pytest.approx(1.2, abs=0.04), name
        assert s['mean_error'] == pytest.approx(0.2, abs=0.04), name
    rows = list(csv.DictReader((folder / 'pictures.csv').open()))
    assert len(rows) == result['pictures']
    assert 'Camera depth against the L2' in output[0]


def test_a_model_that_answers_differently_here_is_refused(tmp_path):
    make_model(tmp_path / 'model', wrong_check=True)
    process = start('camera_depth.py', environment(), model=tmp_path / 'model', runtime=runtime())
    output = process.communicate(timeout=300)[0]
    assert process.returncode != 0
    assert 'Not running it' in output


def test_raw_and_compressed_pictures_decode_to_the_same_rgb():
    import importlib.util
    import cv2
    from sensor_msgs.msg import CompressedImage
    module_spec = importlib.util.spec_from_file_location('node', PACKAGE / 'scripts' / 'camera_depth.py')
    module = importlib.util.module_from_spec(module_spec)
    module_spec.loader.exec_module(module)
    rgb = np.zeros((4, 6, 3), np.uint8)
    rgb[:, :3], rgb[:, 3:] = (200, 10, 30), (5, 90, 250)
    bgr = rgb[..., ::-1]
    padded = np.zeros((4, 20), np.uint8)       # rows longer than the picture
    padded[:, :18] = bgr.reshape(4, 18)
    messages = [Image(width=6, height=4, step=18, encoding='rgb8', data=array.array('B', rgb.tobytes())),
                Image(width=6, height=4, step=20, encoding='bgr8', data=array.array('B', padded.tobytes())),
                CompressedImage(format='png', data=cv2.imencode('.png', bgr)[1].tobytes())]
    for msg in messages:
        assert np.array_equal(module.CameraDepth._decode(None, msg), rgb)
    with pytest.raises(ValueError, match='16UC1'):
        module.CameraDepth._decode(None, Image(encoding='16UC1'))
