import numpy as np
import pytest

from feedback_pipeline.lidar_sweep_merge import merge_to_current_ego


def test_ego_motion_compensated_and_intensity_retained():
    previous = np.array([[10, 0, 0, .3]], dtype=np.float32)
    current = np.array([[9, 0, 0, .7]], dtype=np.float32)
    old = np.eye(4)
    new = np.eye(4)
    new[0, 3] = 1
    merged = merge_to_current_ego(previous, current, old, new, np.eye(4))
    np.testing.assert_allclose(merged[:, :3], [[9, 0, 0], [9, 0, 0]])
    np.testing.assert_allclose(merged[:, 3], [.3, .7])


def test_invalid_pose_and_wrong_dtype_rejected():
    points = np.ones((1, 4), dtype=np.float32)
    with pytest.raises(ValueError):
        merge_to_current_ego(points, points, np.zeros((4, 4)), np.eye(4), np.eye(4))
    with pytest.raises(ValueError):
        merge_to_current_ego(points.astype(np.float64), points, np.eye(4), np.eye(4), np.eye(4))
