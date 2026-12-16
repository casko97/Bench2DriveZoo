import numpy as np
import pytest
from feedback_pipeline.openloop_actor_geometry import actor_to_mini_world, predicted_lidar_box


def test_actor_transform_changes_world_and_local_y_axes():
    transform = np.asarray(actor_to_mini_world({'x': 10., 'y': 3., 'z': 1.},
                                                {'pitch': 0., 'roll': 0., 'yaw': 90.}))
    assert transform[:3, 3] == pytest.approx([10., -3., 1.])
    assert np.allclose(transform[:2, :2], [[0., 1.], [-1., 0.]], atol=1e-12)


def test_non_finite_transform_is_rejected():
    with pytest.raises(ValueError):
        actor_to_mini_world({'x': float('nan'), 'y': 0., 'z': 0.}, {'pitch': 0., 'roll': 0., 'yaw': 0.})


def test_predicted_box_converts_axes_dimensions_and_forward_velocity():
    result = predicted_lidar_box(np.eye(4), np.eye(4), [4., 3., 2.], [2., 1., .5], 5.)
    assert result == pytest.approx([4., -3., 2., 2., 4., 1., -np.pi/2, 5., 0.])
    with pytest.raises(ValueError):
        predicted_lidar_box(np.eye(4), np.eye(4), [0., 0., 0.], [0., 1., 1.], 0.)
