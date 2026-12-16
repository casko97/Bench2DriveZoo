"""Diagnostic dynamic-actor boxes and collector-style LiDAR counts."""
import ast
import math
from pathlib import Path

import numpy as np
from .lidar_point_count import count_vehicle_points
from .openloop_actor_geometry import actor_to_mini_world, predicted_lidar_box
from .openloop_camera_calibration import carla_transform_matrix
from .openloop_lidar_calibration import predicted_mini_world_to_lidar


def load_vad_mapping(path):
    tree = ast.parse(Path(path).read_text())
    assignments = [node for node in tree.body if isinstance(node, ast.Assign) and
                   any(isinstance(target, ast.Name) and target.id == 'NameMapping' for target in node.targets)]
    if len(assignments) != 1:
        raise ValueError('VAD NameMapping is missing or ambiguous')
    value = ast.literal_eval(assignments[0].value)
    if not isinstance(value, dict) or any(not isinstance(k, str) or not isinstance(v, str) for k, v in value.items()):
        raise ValueError('unsupported VAD NameMapping')
    return value


def annotate_dynamic_actor(actor, ego, lidar_spec, current_points, merged_points, mapping):
    """Use canonical CARLA actor dictionaries; returns estimates, not GT labels."""
    if not actor['type'].startswith(('vehicle.', 'walker.pedestrian.')):
        raise ValueError('dynamic vehicle or pedestrian required')
    loc, rot = actor['location'], actor['rotation']
    ego_loc, ego_rot = ego['location'], ego['rotation']
    box = actor['bounding_box']
    actor_transform = carla_transform_matrix(dict(zip(('x', 'y', 'z'), loc)), dict(zip(('pitch', 'yaw', 'roll'), rot)))
    ego_transform = carla_transform_matrix(dict(zip(('x', 'y', 'z'), ego_loc)), dict(zip(('pitch', 'yaw', 'roll'), ego_rot)))
    extent = box['extent']
    yaw, ego_yaw = math.radians(rot[1]), math.radians(ego_rot[1])
    current_count = count_vehicle_points(current_points, ego_transform, actor_transform, yaw, ego_yaw, extent)
    merged_count = count_vehicle_points(merged_points, ego_transform, actor_transform, yaw, ego_yaw, extent)
    predicted_box = None
    reason = None
    if not actor['type'].startswith('vehicle.'):
        reason = 'minisplit pedestrian box conversion is not validated'
    elif any(abs(v) > 1e-5 for v in box['rotation']):
        reason = 'nonzero local bounding-box rotation is not supported'
    else:
        center = (actor_transform @ np.r_[box['location'], 1.])[:3]
        velocity = np.asarray(actor['velocity'], dtype=np.float64)
        speed = float(velocity @ actor_transform[:3, 0])
        npc2world = actor_to_mini_world(dict(zip(('x', 'y', 'z'), loc)), dict(zip(('pitch', 'yaw', 'roll'), rot)))
        world2lidar = predicted_mini_world_to_lidar(lidar_spec,
            dict(zip(('x', 'y', 'z'), ego_loc)), dict(zip(('pitch', 'yaw', 'roll'), ego_rot)))
        predicted_box = predicted_lidar_box(world2lidar, npc2world, center, extent, speed)
    return {'id': actor['id'], 'type': actor['type'],
            'collector_class': 'vehicle' if actor['type'].startswith('vehicle.') else 'walker',
            'vad_class': mapping.get(actor['type']), 'num_points_current_half_sweep': current_count,
            'num_points_merged_diagnostic': merged_count, 'predicted_box': predicted_box,
            'predicted_box_unsupported_reason': reason, 'visibility': None}
