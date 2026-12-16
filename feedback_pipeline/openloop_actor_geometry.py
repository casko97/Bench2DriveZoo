"""Diagnostic CARLA actor transforms in the B2D mini world-axis convention."""
import numpy as np
from .openloop_camera_calibration import carla_transform_matrix


def actor_to_mini_world(location, rotation_degrees):
    """Convert actor-local-to-world CARLA transform; not a GT box conversion."""
    basis = np.diag([1., -1., 1., 1.])
    return (basis @ carla_transform_matrix(location, rotation_degrees) @ basis).tolist()


def predicted_lidar_box(world2lidar, npc2world, box_center_world_carla, extent, forward_speed):
    """Derive a mini-style 9-vector; caller supplies a modeled LiDAR frame.

    Class, visibility and LiDAR counts are not inferred. The velocity uses the
    benchmark collector's scalar forward-speed representation.
    """
    world2lidar = np.asarray(world2lidar, dtype=float)
    npc2world = np.asarray(npc2world, dtype=float)
    center = np.asarray(box_center_world_carla, dtype=float)
    extent = np.asarray(extent, dtype=float)
    if (world2lidar.shape != (4, 4) or npc2world.shape != (4, 4) or center.shape != (3,) or
            extent.shape != (3,) or not np.isfinite(world2lidar).all() or not np.isfinite(npc2world).all() or
            not np.isfinite(center).all() or not np.isfinite(extent).all() or (extent <= 0).any() or
            not np.isfinite(forward_speed)):
        raise ValueError('invalid box inputs')
    basis = np.diag([1., -1., 1., 1.])
    position = (world2lidar @ basis @ np.r_[center, 1.])[:3]
    local_actor = world2lidar @ npc2world
    yaw = -np.arctan2(local_actor[1, 0], local_actor[0, 0]) - np.pi / 2
    velocity = local_actor[:2, 0] * forward_speed
    return np.r_[position, extent[[1, 0, 2]] * 2, yaw, velocity].tolist()
