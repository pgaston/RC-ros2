"""Reads the bags' messages straight from MCAP, with no ROS: the few message
types RC-ros2 records, decoded from CDR. Never writes to a bag."""
import pathlib
import struct

import numpy as np
from mcap.records import Channel, Message, Schema
from mcap.stream_reader import StreamReader
from rc_hardware_control import l2_range

CLOUD, IMU = l2_range.RAW_CLOUD, '/unilidar/imu'
IMAGES = ('/camera/color/image_raw/compressed', '/camera/color/image_raw')
CAMERA_INFO = '/camera/color/camera_info'

_NUMPY = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}


class Cdr:
    """Just enough of a CDR reader. Alignment counts from after the 4-byte header."""

    def __init__(self, data):
        self.data, self.at = data, 4
        self.order = '<' if data[1] & 1 else '>'

    def get(self, code, n=1):
        size = struct.calcsize(code)
        self.at += -(self.at - 4) % size
        values = struct.unpack_from(f'{self.order}{n}{code}', self.data, self.at)
        self.at += size * n
        return values[0] if n == 1 else values

    def string(self):
        n = self.get('I')
        text = bytes(self.data[self.at:self.at + n]).rstrip(b'\0').decode(errors='replace')
        self.at += n
        return text

    def blob(self):
        n = self.get('I')
        self.at += n
        return self.data[self.at - n:self.at]

    def doubles(self):
        n = self.get('I')
        return np.array(struct.unpack_from(f'{self.order}{n}d', self.data, self._align8(n * 8)))

    def _align8(self, size):
        if size:
            self.at += -(self.at - 4) % 8
        start = self.at
        self.at += size
        return start

    def header(self):
        """(stamp in ns, frame_id)"""
        sec, nanosec = self.get('i'), self.get('I')
        return sec * 10**9 + nanosec, self.string()


def decode_cloud(data):
    """{'stamp', 'xyz' (N, 3), 'intensity', 'time' (s after stamp)}, finite points only,
    with the L2's range error taken out as on the car (l2_range.py)."""
    c = Cdr(data)
    stamp, _ = c.header()
    c.get('I', 2)
    fields = {}
    for _ in range(c.get('I')):
        name, offset, kind, _ = c.string(), c.get('I'), c.get('B'), c.get('I')
        fields[name] = (offset, c.order + _NUMPY[kind])
    c.get('B')
    step, _ = c.get('I', 2)
    raw = c.blob()
    points = np.frombuffer(raw, np.dtype({
        'names': list(fields), 'formats': [f[1] for f in fields.values()],
        'offsets': [f[0] for f in fields.values()], 'itemsize': step}))
    xyz = np.stack([points['x'], points['y'], points['z']], axis=1).astype(np.float64)
    keep = np.isfinite(xyz).all(axis=1)
    zeros = np.zeros(len(xyz))
    return {'stamp': stamp, 'xyz': l2_range.correct(xyz[keep]),
            'intensity': np.asarray(points['intensity'] if 'intensity' in fields else zeros)[keep],
            'time': np.asarray(points['time'] if 'time' in fields else zeros, float)[keep]}


def decode_image(data, compressed):
    """(stamp, BGR image)."""
    import cv2
    c = Cdr(data)
    stamp, _ = c.header()
    if compressed:
        c.string()
        return stamp, cv2.imdecode(np.frombuffer(c.blob(), np.uint8), cv2.IMREAD_COLOR)
    height, width = c.get('I', 2)
    encoding = c.string()
    c.get('B')
    step = c.get('I')
    if encoding not in ('rgb8', 'bgr8'):
        raise ValueError(f'unsupported image encoding {encoding}')
    image = np.frombuffer(c.blob(), np.uint8).reshape(height, step)[:, :width * 3].reshape(height, width, 3)
    return stamp, image[:, :, ::-1].copy() if encoding == 'rgb8' else image.copy()


def decode_camera_info(data):
    c = Cdr(data)
    c.header()
    height, width = c.get('I', 2)
    model, d, k = c.string(), c.doubles(), c.get('d', 9)
    return {'width': width, 'height': height, 'model': model,
            'd': [float(v) for v in d], 'k': [float(v) for v in k]}


def decode_imu(data):
    """(stamp, gyro, accel)"""
    c = Cdr(data)
    stamp, _ = c.header()
    v = c.get('d', 37)
    return stamp, v[13:16], v[25:28]


def decode_transforms(data):
    c = Cdr(data)
    out = []
    for _ in range(c.get('I')):
        _, parent = c.header()
        child = c.string()
        v = c.get('d', 7)
        out.append((parent, child, v[:3], v[3:]))
    return out


class BagError(Exception):
    pass


def messages(folder, topics=None, errors=None):
    """Yields (topic, type, log time ns, bytes) in file order. A cut-off file is
    read as far as it goes; the reason is appended to errors, if given."""
    files = sorted(pathlib.Path(folder).glob('*.mcap'))
    if not files:
        raise BagError(f'no .mcap file in {folder}')
    for path in files:
        schemas, channels = {}, {}
        with path.open('rb') as stream:
            try:
                for r in StreamReader(stream).records:
                    if isinstance(r, Message):
                        channel = channels[r.channel_id]
                        if topics is None or channel.topic in topics:
                            yield channel.topic, schemas[channel.schema_id], r.log_time, r.data
                    elif isinstance(r, Schema):
                        schemas[r.id] = r.name
                    elif isinstance(r, Channel):
                        channels[r.id] = r
            except GeneratorExit:
                raise
            except Exception as e:
                if errors is None:
                    raise BagError(f'{path.name} is cut off or damaged ({type(e).__name__}: {e})') from e
                errors.append(f'{path.name} is cut off or damaged ({type(e).__name__}); '
                              'read up to that point')
