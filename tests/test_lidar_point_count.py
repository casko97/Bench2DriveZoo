import math
import numpy as np
import pytest
from feedback_pipeline.lidar_point_count import count_vehicle_points


def test_counts_strict_interior_with_actor_rotation_and_translation():
    ego = np.eye(4)
    actor = np.eye(4)
    actor[:3, 3] = [3., 0., 0.]
    points = [[3., 0., 0.], [3., 1.5, 0.], [4., 0., 0.], [10., 0., 0.]]
    assert count_vehicle_points(points, ego, actor, math.pi/2, 0., [2., 1., 1.]) == 2


def test_non_finite_cloud_rejected():
    with pytest.raises(ValueError):
        count_vehicle_points([[float('nan'), 0., 0.]], np.eye(4), np.eye(4), 0., 0., [1., 1., 1.])
