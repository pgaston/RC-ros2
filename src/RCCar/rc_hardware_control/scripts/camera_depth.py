#!/usr/bin/env python3
"""Camera depth: metric depth from the colour camera alone, by an exported Depth
Anything V2 model (analysis/lab export). For testing against the L2
(camera_depth_test.launch.py): no other launch runs it and nothing drives on it.

Publishes, stamped as the picture they came from:
    /camera_depth/image        32FC1, metres along the camera's axis, the network's size
    /camera_depth/camera_info  the undistorted pinhole camera at that size
    /camera_depth/points       the same as a thinned cloud, to lay over the L2's

At start it runs the picture kept with the model and refuses to go on if the depth
is not what PyTorch gave on the desktop: FP16 can go wrong without an error.

It also places the camera on the car's TF tree, which the RealSense driver does not
do here (publish_tf is off): from a calibration made by "lab calib-import" if one is
given, else from the URDF's tape-measured camera_link.

Parameters: model (folder), calibration (json), runtime (tensorrt or onnxruntime),
image_topic (raw, or ending in /compressed), camera_info_topic, rate_hz,
points_stride, max_depth.
"""
import array
import json
import pathlib
import signal
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from tf2_ros import StaticTransformBroadcaster

from rc_hardware_control.camera_depth import ModelSpec, check_output, depth_points, scaled_intrinsics
from rc_hardware_control.camera_preview import FrameGate
from rc_hardware_control.depth_engine import RUNTIMES

# Only the newest picture: when the model is slower than the camera the rest are dropped.
NEWEST = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
# An optical frame (z forward, x right, y down) in a body frame (x forward, z up).
OPTICAL = (-0.5, 0.5, -0.5, 0.5)


class CameraDepth(Node):
    def __init__(self):
        super().__init__('camera_depth')
        folder = self._parameter('model', '')
        self._calibration = self._parameter('calibration', '')
        runtime = self._parameter('runtime', 'tensorrt')
        topic = self._parameter('image_topic', '/camera/color/image_raw')
        info_topic = self._parameter('camera_info_topic', '/camera/color/camera_info')
        self._gate = FrameGate(self._parameter('rate_hz', 10.0))
        self._stride = self._parameter('points_stride', 6)
        self._max_depth = self._parameter('max_depth', 20.0)
        if not folder:
            raise SystemExit('camera_depth: give the exported model folder, model:=~/.ros/depth_models/<name>')
        if runtime not in RUNTIMES:
            raise SystemExit(f'camera_depth: runtime must be one of {sorted(RUNTIMES)}')
        self._transform = self._read_calibration()

        self._spec = ModelSpec(folder)
        self._engine = RUNTIMES[runtime](self._spec, self.get_logger().info)
        self._check()

        self._info = self._maps = self._k = None
        self._frame_sent = False
        self._warned = set()
        self._times, self._since = [], time.monotonic()
        self._static_tf = StaticTransformBroadcaster(self)
        self._images = self.create_publisher(Image, '/camera_depth/image', 5)
        self._infos = self.create_publisher(CameraInfo, '/camera_depth/camera_info', 5)
        self._clouds = self.create_publisher(PointCloud2, '/camera_depth/points', 1)
        self.create_subscription(CameraInfo, info_topic, self._on_info, NEWEST)
        compressed = topic.endswith('/compressed')
        self.create_subscription(CompressedImage if compressed else Image, topic, self._on_image, NEWEST)
        self.create_timer(10.0, self._report)
        self.get_logger().info(f'{topic} -> /camera_depth/image with {self._spec.name}, '
                               f'{self._spec.width}x{self._spec.height}, {runtime}')

    def _parameter(self, name, default):
        self.declare_parameter(name, default)
        return self.get_parameter(name).value

    def _warn_once(self, reason):
        if reason not in self._warned:
            self._warned.add(reason)
            self.get_logger().warning(reason)

    def _read_calibration(self):
        """(parent frame, translation, quaternion) of the camera's optical frame."""
        if not self._calibration:
            self.get_logger().warning("no calibration given: the camera's place is the URDF's tape measurement. "
                                      'Good enough to look at; a degree off spoils scores at edges')
            return 'camera_link', (0.0, 0.0, 0.0), OPTICAL
        record = json.loads(pathlib.Path(self._calibration).expanduser().read_text())
        if record.get('source') == 'guess':
            self.get_logger().warning(f'{self._calibration} is a guess, not a calibration')
        vector = [float(v) for v in record['T_lidar_camera']]
        return 'unilidar_lidar', vector[:3], vector[3:7]

    def _check(self):
        path = self._spec.folder / 'check.npz'
        kept = np.load(path)
        self._engine.run(kept['image'])   # the first run is slow
        start = time.perf_counter()
        output = self._engine.run(kept['image'])
        took = time.perf_counter() - start
        median, worst = check_output(output, kept['depth'])
        if median > 0.02 or worst > 0.10:
            raise SystemExit(f'camera_depth: the model does not give the depth it gave on the desktop '
                             f'(median {median:.1%} off, 95th percentile {worst:.1%}). Not running it.')
        self.get_logger().info(f'model checked: within {median:.2%} of the desktop, {took * 1000:.0f} ms a picture')

    def _on_info(self, msg: CameraInfo):
        """The camera is read once; the lens does not change while driving."""
        if self._info is not None or msg.k[0] <= 0:
            return
        size = (msg.width, msg.height)
        if not self._spec.fits(*size):
            self._warn_once(f'the camera is {msg.width}x{msg.height} but the model takes '
                            f'{self._spec.width}x{self._spec.height}, another shape: export it for this camera')
            return
        k, d = np.array(msg.k).reshape(3, 3), np.array(msg.d)
        if np.any(np.abs(d) > 1e-9):
            if msg.distortion_model not in ('plumb_bob', 'rational_polynomial'):
                self._warn_once(f'lens model {msg.distortion_model} is not supported')
                return
            self._maps = cv2.initUndistortRectifyMap(k, d, None, k, size, cv2.CV_16SC2)
        self._fx, self._size = float(k[0, 0]), size
        self._k = scaled_intrinsics((k[0, 0], k[1, 1], k[0, 2], k[1, 2]), size,
                                    (self._spec.width, self._spec.height))
        fx, fy, cx, cy = map(float, self._k)
        self._info = CameraInfo(width=self._spec.width, height=self._spec.height, distortion_model='plumb_bob',
                                d=[0.0] * 5, k=[fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
                                r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                                p=[fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0])

    def _decode(self, msg):
        if isinstance(msg, CompressedImage):
            image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                raise ValueError('a compressed picture that cannot be decoded')
            return cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        if msg.encoding not in ('rgb8', 'bgr8'):
            raise ValueError(f'encoding {msg.encoding} is not supported (rgb8, bgr8)')
        image = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
        image = image.reshape(msg.height, msg.width, 3)
        return image if msg.encoding == 'rgb8' else cv2.cvtColor(image, cv2.COLOR_BGR2RGB)

    def _on_image(self, msg):
        if self._info is None:
            self._warn_once('waiting for camera_info')
            return
        if not self._gate.admit(time.monotonic()):
            return
        start = time.perf_counter()
        try:
            image = self._decode(msg)
            if image.shape[1::-1] != self._size:
                raise ValueError(f'pictures are {image.shape[1]}x{image.shape[0]}, camera_info says '
                                 f'{self._size[0]}x{self._size[1]}')
        except ValueError as error:
            self._warn_once(f'skipping pictures: {error}')
            return
        # The same steps, in the same order, as the training pairs were made with.
        if self._maps is not None:
            image = cv2.remap(image, *self._maps, cv2.INTER_LINEAR)
        image = cv2.resize(image, (self._spec.width, self._spec.height), interpolation=cv2.INTER_AREA)
        output = self._engine.run(self._spec.tensor(image))
        depth = self._spec.metres(output, self._fx, self._size[0]).astype(np.float32)
        self._times.append(time.perf_counter() - start)
        self._publish(msg.header, depth)

    def _publish(self, header, depth):
        if not self._frame_sent:
            self._send_frame(header)
        out = Image(header=header, height=depth.shape[0], width=depth.shape[1], encoding='32FC1',
                    is_bigendian=0, step=depth.shape[1] * 4)
        out.data = array.array('B', depth.tobytes())
        self._info.header = header
        self._infos.publish(self._info)
        self._images.publish(out)
        if self._clouds.get_subscription_count():
            self._clouds.publish(create_cloud_xyz32(
                header, depth_points(depth, self._k, self._stride, self._max_depth)))

    def _send_frame(self, header):
        parent, translation, rotation = self._transform
        tf = TransformStamped()
        tf.header.stamp = header.stamp
        tf.header.frame_id, tf.child_frame_id = parent, header.frame_id
        t, r = tf.transform.translation, tf.transform.rotation
        t.x, t.y, t.z = translation
        r.x, r.y, r.z, r.w = rotation
        self._static_tf.sendTransform(tf)
        self._frame_sent = True

    def _report(self):
        now = time.monotonic()
        if self._times:
            self.get_logger().info(f'{len(self._times) / (now - self._since):.1f} depth pictures a second, '
                                   f'{np.median(self._times) * 1000:.0f} ms each')
        else:
            self.get_logger().warning('no pictures in the last 10 s: is the camera running?')
        self._times, self._since = [], now


def main():
    rclpy.init()
    node = None
    try:
        node = CameraDepth()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ctrl-C reaches this twice, from the terminal and from the launch.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
