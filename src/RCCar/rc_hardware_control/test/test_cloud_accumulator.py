"""The cloud accumulator's pure part: decay window, transform, voxel thinning."""
import numpy as np
import pytest

from rc_hardware_control.cloud_accumulator import CloudWindow, transform_points, voxel_thin


def test_identity_transform_leaves_points():
    pts = np.array([[1.0, 2.0, 3.0]], dtype=np.float32)
    out = transform_points(pts, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    assert np.allclose(out, pts)


def test_transform_rotates_then_translates():
    # 90 deg about z: x -> y, then up 1 m.
    s = np.sqrt(0.5)
    out = transform_points(np.array([[1.0, 0.0, 0.0]]), (0.0, 0.0, 1.0), (0.0, 0.0, s, s))
    assert np.allclose(out, [[0.0, 1.0, 1.0]], atol=1e-6)


def test_voxel_thin_keeps_one_point_per_cell():
    pts = np.array([[0.01, 0.01, 0.0], [0.02, 0.03, 0.01], [0.5, 0.0, 0.0]])
    assert len(voxel_thin(pts, 0.1)) == 2


def test_voxel_zero_keeps_everything():
    pts = np.random.rand(10, 3)
    assert len(voxel_thin(pts, 0.0)) == 10


def test_window_drops_clouds_older_than_the_decay():
    window = CloudWindow(decay_s=2.0)
    window.add(0.0, np.zeros((5, 3)))
    window.add(1.5, np.ones((3, 3)))
    assert len(window.points(now_s=1.9)) == 8
    assert len(window.points(now_s=2.5)) == 3
    assert len(window.points(now_s=10.0)) == 0


def test_window_with_nothing_gives_an_empty_array():
    assert CloudWindow(decay_s=1.0).points(now_s=0.0).shape == (0, 3)


def test_decay_must_be_positive():
    with pytest.raises(ValueError):
        CloudWindow(decay_s=0.0)


def test_voxel_thin_matches_one_point_per_occupied_cell():
    rng = np.random.default_rng(0)
    pts = rng.uniform(-5.0, 5.0, size=(5000, 3))
    thinned = voxel_thin(pts, 0.5)
    cells = {tuple(c) for c in np.floor(pts / 0.5).astype(int)}
    assert len(thinned) == len(cells)
    assert len({tuple(c) for c in np.floor(thinned / 0.5).astype(int)}) == len(cells)
