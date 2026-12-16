"""Derive Bench2Drive mini LiDAR transforms from a CARLA rigid mount."""
import numpy as np

from .openloop_camera_calibration import carla_transform_matrix

_LEFT_TO_RIGHT = np.diag([1., -1., 1., 1.])
_LIDAR_TO_RIGHT_EGO = np.array([[0., 1., 0., 0.], [-1., 0., 0., 0.],
                                 [0., 0., 1., 0.], [0., 0., 0., 1.]])
_LEFT_EGO_TO_LIDAR = np.array([[0., 1., 0., 0.], [1., 0., 0., 0.],
                               [0., 0., 1., 0.], [0., 0., 0., 1.]])


def lidar_mount(spec):
    if not isinstance(spec, dict) or spec.get('id') != 'LIDAR_TOP' or spec.get('type') != 'sensor.lidar.ray_cast':
        raise ValueError('LIDAR_TOP ray-cast sensor configuration required')
    return carla_transform_matrix({k: spec.get(k) for k in ('x', 'y', 'z')},
                                  {k: spec.get(k) for k in ('pitch', 'roll', 'yaw')})


def mini_lidar_to_ego(spec):
    """Apply the local mini converter's raw-LiDAR-to-dataset-ego convention."""
    return _LEFT_TO_RIGHT @ lidar_mount(spec) @ _LEFT_TO_RIGHT @ _LIDAR_TO_RIGHT_EGO


def mini_world_to_lidar(carla_world_to_sensor):
    """Apply the mini converter to an observed CARLA world-to-sensor matrix."""
    m = np.asarray(carla_world_to_sensor, dtype=np.float64)
    if m.shape != (4, 4) or not np.isfinite(m).all() or not np.allclose(m[3], [0., 0., 0., 1.]):
        raise ValueError('invalid CARLA world-to-sensor matrix')
    return _LEFT_EGO_TO_LIDAR @ m @ _LEFT_TO_RIGHT


def predicted_mini_world_to_lidar(spec, ego_location, ego_rotation):
    """Model a rigid sensor mount; not a measured cast-time transform."""
    ego_to_world = carla_transform_matrix(ego_location, ego_rotation)
    return mini_world_to_lidar(np.linalg.inv(ego_to_world @ lidar_mount(spec)))
