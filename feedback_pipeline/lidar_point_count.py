"""Reproduce the benchmark collector's dynamic-vehicle LiDAR point test."""
import math
import numpy as np


def count_vehicle_points(ego_lidar_xyz, ego_to_world, actor_to_world, actor_yaw, ego_yaw, extent):
    """Count strict in-box points using the collector's actor-origin convention.

    Points must be in CARLA ego coordinates, and matrices in CARLA world axes.
    This matches the collector's yaw-only box test, including its omission of
    bounding-box center offsets and pitch/roll in the point-in-box rotation.
    """
    points = np.asarray(ego_lidar_xyz, dtype=np.float64)
    ego = np.asarray(ego_to_world, dtype=np.float64)
    actor = np.asarray(actor_to_world, dtype=np.float64)
    size = np.asarray(extent, dtype=np.float64)
    if (points.ndim != 2 or points.shape[1] != 3 or ego.shape != (4, 4) or actor.shape != (4, 4) or
            size.shape != (3,) or not np.isfinite(points).all() or not np.isfinite(ego).all() or
            not np.isfinite(actor).all() or not np.isfinite(size).all() or (size <= 0).any() or
            not math.isfinite(actor_yaw) or not math.isfinite(ego_yaw)):
        raise ValueError('invalid LiDAR point-count inputs')
    relative = ego[:3, :3].T @ (actor[:3, 3] - ego[:3, 3])
    yaw = actor_yaw - ego_yaw
    c, s = math.cos(yaw), math.sin(yaw)
    rotation = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
    local = (points - relative) @ rotation
    return int(np.all((local < size) & (local > -size), axis=1).sum())
