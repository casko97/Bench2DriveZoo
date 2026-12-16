"""Approximate one ego-frame cloud from adjacent CARLA sensor sweeps."""
import numpy as np

from .lidar_capture import validate_lidar_points


def _rigid(value):
    m = np.asarray(value, dtype=np.float64)
    if (m.shape != (4, 4) or not np.isfinite(m).all() or
            not np.allclose(m[3], [0, 0, 0, 1], atol=1e-8, rtol=0) or
            not np.allclose(m[:3, :3].T @ m[:3, :3], np.eye(3), atol=1e-5, rtol=0) or
            not np.isclose(np.linalg.det(m[:3, :3]), 1., atol=1e-5, rtol=0)):
        raise ValueError('expected rigid transform')
    return m


def merge_to_current_ego(previous, current, previous_ego_to_world, current_ego_to_world, sensor_to_ego):
    """Return previous and current raw XYZ/intensity in current CARLA ego axes.

    Ego motion is compensated using sampled rigid transforms. Dynamic object
    motion and the exact cast-time sensor pose are not compensated.
    """
    validate_lidar_points(previous)
    validate_lidar_points(current)
    before, now, mount = map(_rigid, (previous_ego_to_world, current_ego_to_world, sensor_to_ego))
    prior_transform = np.linalg.solve(now, before @ mount)
    def apply(points, matrix):
        xyz = np.asarray(points[:, :3], dtype=np.float64) @ matrix[:3, :3].T + matrix[:3, 3]
        return np.column_stack((xyz, points[:, 3])).astype(np.float32)
    return np.concatenate((apply(previous, prior_transform), apply(current, mount)))
