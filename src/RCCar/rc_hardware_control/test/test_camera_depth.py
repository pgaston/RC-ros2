"""Depth from the camera against the L2: the arithmetic, and that the test launch
stays out of every other launch. No GPU, model or camera."""
import json
import pathlib

import numpy as np
import pytest

from rc_hardware_control.camera_depth import (ModelSpec, Scores, check_output, depth_points, match,
                                              scaled_intrinsics)

PACKAGE = pathlib.Path(__file__).resolve().parents[1]
K = (300.0, 300.0, 160.0, 120.0)


def spec(tmp_path, f_model=300.0):
    (tmp_path / 'model.json').write_text(json.dumps(
        {'name': 'm', 'input': [320, 240], 'f_model_px': f_model, 'mean': [0.5] * 3, 'std': [0.25] * 3}))
    return ModelSpec(tmp_path)


def test_a_camera_with_twice_the_focal_length_doubles_the_depth(tmp_path):
    # 640 wide with f 1200 is f 600 at the network's 320: twice f_model.
    output = np.ones((240, 320), np.float32)
    assert np.allclose(spec(tmp_path).metres(output, 1200.0, 640), 2.0)
    assert np.allclose(spec(tmp_path).metres(output, 600.0, 640), 1.0)


def test_a_model_as_downloaded_is_left_alone(tmp_path):
    assert np.allclose(spec(tmp_path, None).metres(np.ones((2, 2)), 1200.0, 640), 1.0)


def test_input_is_normalised_channels_first(tmp_path):
    rgb = np.zeros((240, 320, 3), np.uint8)
    rgb[..., 0] = 255
    x = spec(tmp_path).tensor(rgb)
    assert x.shape == (1, 3, 240, 320) and x.dtype == np.float32
    assert np.allclose(x[0, 0], 2.0) and np.allclose(x[0, 1:], -2.0)


def test_only_cameras_of_the_models_shape_fit(tmp_path):
    assert spec(tmp_path).fits(640, 480)
    assert not spec(tmp_path).fits(1280, 720)


def test_a_missing_model_says_what_to_do(tmp_path):
    with pytest.raises(FileNotFoundError, match='lab export'):
        ModelSpec(tmp_path / 'nothing')


def test_check_output_catches_nan_and_drift():
    good = np.full((4, 4), 2.0)
    assert check_output(good * 1.01, good)[0] == pytest.approx(0.01)
    assert check_output(np.full((4, 4), np.nan), good)[0] == float('inf')


def test_points_from_depth_come_back_to_the_same_depth():
    depth = np.fromfunction(lambda v, u: 2 + u / 100 + v / 200, (240, 320)).astype(np.float32)
    points = depth_points(depth, K, 4, 20.0)
    index, _, _, lidar, camera = match(depth, K, points)
    assert len(index) > 4000
    assert np.allclose(lidar, camera, atol=1e-4)


def test_points_behind_a_nearer_thing_are_not_compared():
    depth = np.full((240, 320), 5.0, np.float32)
    wall = depth_points(depth, K, 2, 20.0)
    box = wall[(abs(wall[:, 0]) < 0.5) & (abs(wall[:, 1]) < 0.5)] * 0.4   # the same pixels, at 2 m
    index, _, _, lidar, _ = match(depth, K, np.vstack([wall, box]))
    hidden = np.flatnonzero((abs(wall[:, 0]) < 0.4) & (abs(wall[:, 1]) < 0.4))
    assert not set(hidden) & set(index)
    assert (lidar == 2.0).any()


def test_points_behind_the_camera_are_ignored():
    assert len(match(np.ones((240, 320)), K, np.array([[0.0, 0.0, -2.0]]))[0]) == 0


def test_scores_tell_too_far_from_too_near_and_pick_out_obstacles():
    scores = Scores()
    lidar = np.array([1.0, 1.0, 4.0, 4.0, 8.0])
    camera = np.array([1.5, 0.5, 4.0, 4.0, 8.0])
    height = np.array([0.0, 0.5, 0.0, 0.5, 0.5])
    scores.add(lidar, camera, height)
    s = scores.summary()
    assert s['0.3-2 m'] == {'points': 2, 'mean_error': 0.5, 'median_ratio': pytest.approx(0.505),
                            'too_far': 0.5, 'too_near': 0.5}
    assert s['5-10 m']['mean_error'] == 0
    assert s['obstacles < 5 m']['points'] == 2   # not the one 8 m away
    assert s['obstacles < 5 m']['too_near'] == 0.5
    assert s['10-20 m'] == {'points': 0}
    assert 'obstacles' in scores.table()


def test_intrinsics_scale_with_the_picture():
    assert scaled_intrinsics((600, 600, 320, 240), (640, 480), (320, 240)) == (300, 300, 160, 120)


def test_no_other_launch_mentions_the_test():
    for path in (PACKAGE / 'launch').glob('*.py'):
        if path.name != 'camera_depth_test.launch.py':
            text = path.read_text()
            assert 'camera_depth' not in text and 'depth_vs_l2' not in text, path.name
