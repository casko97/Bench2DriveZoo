import numpy as np
import pytest

from feedback_pipeline.lidar_capture import collector_lidar_spec
from feedback_pipeline.openloop_camera_calibration import carla_transform_matrix
from feedback_pipeline.openloop_lidar_calibration import (lidar_mount, mini_lidar_to_ego,
    mini_world_to_lidar, predicted_mini_world_to_lidar)


def test_collector_mount_matches_minisplit_lidar_convention():
    expected = [[0, 1, 0, -.39], [-1, 0, 0, 0], [0, 0, 1, 1.84], [0, 0, 0, 1]]
    np.testing.assert_allclose(mini_lidar_to_ego(collector_lidar_spec()), expected)


def test_predicted_sensor_transform_matches_explicit_rigid_mount():
    spec = collector_lidar_spec()
    loc = {'x': 10, 'y': 3, 'z': .2}
    rot = {'pitch': 2, 'roll': 4, 'yaw': 90}
    world2sensor = np.linalg.inv(carla_transform_matrix(loc, rot) @ lidar_mount(spec))
    np.testing.assert_allclose(predicted_mini_world_to_lidar(spec, loc, rot), mini_world_to_lidar(world2sensor))


def test_rejects_wrong_sensor_or_bad_matrix():
    with pytest.raises(ValueError):
        lidar_mount({'id': 'wrong', 'type': 'sensor.lidar.ray_cast'})
    with pytest.raises(ValueError):
        mini_world_to_lidar(np.zeros((3, 3)))
