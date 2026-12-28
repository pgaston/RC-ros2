"""Depth from one camera, and how it compares with the L2.

Pure numpy, no ROS: camera_depth.py (the node) runs the model, depth_vs_l2.py
scores it against lidar points, and both take their arithmetic from here.

An exported model is a folder (analysis/lab export):
    model.onnx   input 'image' (1, 3, h, w), normalised RGB; output 'depth' (1, h, w)
    model.json   its input size, focal length and normalisation
    check.npz    one input and the depth PyTorch gave for it
"""
import json
import pathlib

import numpy as np

RANGES = ((0.3, 2.0), (2.0, 5.0), (5.0, 10.0), (10.0, 20.0))


class ModelSpec:
    def __init__(self, folder):
        self.folder = pathlib.Path(folder).expanduser()
        path = self.folder / 'model.json'
        if not path.exists():
            raise FileNotFoundError(f'{path} is missing: copy the folder "analysis/lab export" made')
        record = json.loads(path.read_text())
        self.name = record['name']
        self.width, self.height = record['input']
        self.f_model = record['f_model_px']   # None: the model was never trained for one focal length
        self.mean = np.array(record['mean'], np.float32)
        self.std = np.array(record['std'], np.float32)
        self.onnx = self.folder / 'model.onnx'

    def tensor(self, rgb):
        """The network's input from an RGB uint8 picture already at its size."""
        x = (rgb.astype(np.float32) / 255 - self.mean) / self.std
        return np.ascontiguousarray(x.transpose(2, 0, 1)[None])

    def metres(self, output, fx, image_width):
        """Real metres from the network's output. Trained models answer as if every camera had
        f_model; a longer lens makes things look nearer than they are, so scale by the real one."""
        if self.f_model is None:
            return output
        return output * np.float32(fx * self.width / image_width / self.f_model)

    def fits(self, width, height):
        """Whether a camera's shape is near enough the network's not to stretch the picture."""
        return abs((width / height) / (self.width / self.height) - 1) < 0.04


def check_output(output, expected):
    """(median, 95th percentile) relative difference from the depth PyTorch gave."""
    if output.shape != expected.shape or not np.isfinite(output).all():
        return float('inf'), float('inf')
    difference = np.abs(output - expected) / np.maximum(np.abs(expected), 1e-3)
    return float(np.median(difference)), float(np.percentile(difference, 95))


def scaled_intrinsics(k, size, new_size):
    """(fx, fy, cx, cy) after resizing a picture from size to new_size, both (w, h)."""
    sx, sy = new_size[0] / size[0], new_size[1] / size[1]
    return k[0] * sx, k[1] * sy, k[2] * sx, k[3] * sy


def depth_points(depth, k, stride, max_depth):
    """(N, 3) points in the camera's optical frame, one pixel in stride each way."""
    fx, fy, cx, cy = k
    v, u = np.mgrid[stride // 2:depth.shape[0]:stride, stride // 2:depth.shape[1]:stride]
    z = depth[v, u]
    ok = np.isfinite(z) & (z > 0) & (z < max_depth)
    u, v, z = u[ok] + 0.5, v[ok] + 0.5, z[ok]
    return np.column_stack([(u - cx) / fx * z, (v - cy) / fy * z, z]).astype(np.float32)


def visible(u, v, z, shape, cell=4, relative=0.08, margin=0.10):
    """Which points are not behind nearer ones. Compares each point with the nearest in its small
    image cell and those left and right of it: not those above and below, or the floor would hide
    itself. The rule of analysis/rclab/cloud.py, so labels and scores agree."""
    h, w = shape[0] // cell + 1, shape[1] // cell + 1
    cu, cv = (u / cell).astype(int), (v / cell).astype(int)
    nearest = np.full((h, w + 2), np.inf)
    np.minimum.at(nearest, (cv, cu + 1), z)
    nearest[:, 1:-1] = np.minimum(np.minimum(nearest[:, :-2], nearest[:, 1:-1]), nearest[:, 2:])
    return z <= nearest[cv, cu + 1] * (1 + relative) + margin


def match(depth, k, points, max_depth=20.0):
    """Lidar points, in the camera's optical frame, against a depth image.
    Returns (index of the points used, u, v, lidar depth, camera depth)."""
    index = np.flatnonzero((points[:, 2] > RANGES[0][0]) & (points[:, 2] < max_depth))
    x, y, z = points[index].T
    u, v = k[0] * x / z + k[2], k[1] * y / z + k[3]
    inside = (u >= 0) & (v >= 0) & (u < depth.shape[1]) & (v < depth.shape[0])
    index, u, v, z = index[inside], u[inside], v[inside], z[inside]
    if len(index):
        seen = visible(u, v, z, depth.shape)
        index, u, v, z = index[seen], u[seen], v[seen], z[seen]
    u, v = u.astype(int), v.astype(int)
    camera = depth[v, u].astype(float)
    ok = np.isfinite(camera) & (camera > 0)
    return index[ok], u[ok], v[ok], z[ok], camera[ok]


class Scores:
    """Running error of camera depth against lidar depth, by distance, and for obstacles:
    points standing out of the floor near the car, the ones that matter for driving.

    'too far' (more than 25% beyond the lidar) is the dangerous direction: the car would
    drive on. 'too near' only stops it for nothing."""

    GROUPS = [f'{low:g}-{high:g} m' for low, high in RANGES] + ['obstacles < 5 m']
    LIMIT = 0.25

    def __init__(self):
        self.frames = 0
        self._sums = np.zeros((len(self.GROUPS), 4))   # n, |error|, too far, too near
        self._ratios = [np.zeros(400) for _ in self.GROUPS]   # camera/lidar in 0-4, to take medians from

    def add(self, lidar, camera, height):
        """height: of each point above the floor at the car. Returns this frame's mean |error|."""
        error = camera / lidar - 1
        masks = [(lidar >= low) & (lidar < high) for low, high in RANGES]
        masks.append((lidar < 5) & (height > 0.12) & (height < 1.5))
        for i, mask in enumerate(masks):
            e = error[mask]
            self._sums[i] += [len(e), np.abs(e).sum(), (e > self.LIMIT).sum(), (e < -self.LIMIT).sum()]
            self._ratios[i] += np.bincount(np.clip((e + 1) * 100, 0, 399).astype(int), minlength=400)
        self.frames += 1
        return float(np.abs(error).mean())

    def summary(self):
        out = {}
        for name, (n, absolute, far, near), ratios in zip(self.GROUPS, self._sums, self._ratios):
            if not n:
                out[name] = {'points': 0}
                continue
            middle = int(np.searchsorted(np.cumsum(ratios), n / 2))
            out[name] = {'points': int(n), 'mean_error': round(absolute / n, 4),
                         'median_ratio': round((middle + 0.5) / 100, 3),
                         'too_far': round(far / n, 4), 'too_near': round(near / n, 4)}
        return out

    def table(self):
        rows = [f'{"":16}{"points":>9}{"error":>8}{"reads":>9}{"too far":>9}{"too near":>9}']
        for name, s in self.summary().items():
            if not s['points']:
                rows.append(f'{name:16}{0:>9}')
                continue
            rows.append(f'{name:16}{s["points"]:>9}{s["mean_error"]:>8.1%}{s["median_ratio"] - 1:>+9.0%}'
                        f'{s["too_far"]:>9.1%}{s["too_near"]:>9.1%}')
        return '\n'.join(rows)
