"""Keep the last few seconds of lidar points as one cloud, for a viewer with no
decay of its own (Vizanti's point cloud widget draws only the latest message,
and one L2 message is ~1/12 of a sweep).

Pure numpy, no ROS: the node transforms each cloud into the target frame as it
arrives, the window holds them for decay_s, and voxel thinning keeps one point
per cell so the combined cloud stays small enough for the wifi link.
"""
from collections import deque

import numpy as np


def transform_points(points, translation, rotation_xyzw):
    """points (N, 3) rotated by the unit quaternion, then translated."""
    x, y, z, w = rotation_xyzw
    rot = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])
    return np.asarray(points, dtype=np.float64) @ rot.T + np.asarray(translation)


def voxel_thin(points, voxel_m):
    """One point (the first) per voxel_m cube; voxel_m <= 0 keeps every point."""
    if voxel_m <= 0.0 or len(points) == 0:
        return points
    cells = np.floor(points / voxel_m).astype(np.int64)
    cells -= cells.min(axis=0)
    # One integer per cell: np.unique on rows (axis=0) was ~10x slower.
    span = cells.max(axis=0) + 1
    keys = (cells[:, 0] * span[1] + cells[:, 1]) * span[2] + cells[:, 2]
    _, first = np.unique(keys, return_index=True)
    return points[np.sort(first)]


class CloudWindow:
    """Clouds received within the last decay_s seconds."""

    def __init__(self, decay_s):
        if decay_s <= 0.0:
            raise ValueError('decay_s must be positive')
        self._decay_s = decay_s
        self._clouds = deque()

    def add(self, stamp_s, points):
        self._clouds.append((stamp_s, points))

    def points(self, now_s):
        while self._clouds and now_s - self._clouds[0][0] > self._decay_s:
            self._clouds.popleft()
        if not self._clouds:
            return np.zeros((0, 3))
        return np.concatenate([p for _, p in self._clouds])
