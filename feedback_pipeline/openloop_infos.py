"""Turn an accepted VAD/PDM pair into clips that VAD's own dataset loader reads.

Only fields used by B2D_VAD_Dataset are written. Future trajectories, masks and
map labels are not: the loader derives them from consecutive frames, the town
and the pose. Boxes cover vehicles and pedestrians only and ``num_points`` is -1
(unknown), so these clips must not train detection of the other classes.
"""
import math

import numpy as np

from .openloop_actor_geometry import actor_to_mini_world, predicted_lidar_box
from .openloop_camera_calibration import camera_calibration, carla_transform_matrix
from .openloop_lidar_calibration import mini_lidar_to_ego, predicted_mini_world_to_lidar

CAMERA_FOLDERS = {'CAM_FRONT': 'rgb_front', 'CAM_FRONT_LEFT': 'rgb_front_left', 'CAM_FRONT_RIGHT': 'rgb_front_right',
                  'CAM_BACK': 'rgb_back', 'CAM_BACK_LEFT': 'rgb_back_left', 'CAM_BACK_RIGHT': 'rgb_back_right'}
CHANGE_LANE = (5, 6)
FUTURE_FRAMES = 30  # Six steps of 0.5 s at 10 Hz.
PAST_FRAMES = 10  # The loader masks the whole future of a frame with less history than this.
MAX_HEIGHT_DIFFERENCE_M = 10.  # Waiting scenario actors are kept underground.


def _xyz(v):
    return dict(zip(('x', 'y', 'z'), v)) if not isinstance(v, dict) else {k: v[k] for k in ('x', 'y', 'z')}


def _rot(v):
    return (dict(zip(('pitch', 'yaw', 'roll'), v)) if not isinstance(v, dict)
            else {k: v[k] for k in ('pitch', 'yaw', 'roll')})


def downsample(route, spacing=50.):
    """leaderboard.utils.route_manipulation.downsample_route for saved routes."""
    keep, previous, travelled = [], None, 0.
    for i, (point, option) in enumerate(route):
        if (previous is None or option in CHANGE_LANE or (previous != option and previous not in CHANGE_LANE) or
                travelled > spacing or i == len(route) - 1):
            keep.append(i)
            travelled = 0.
        else:
            travelled += math.dist(point, route[i - 1][0])
        previous = option
    return keep


def near_commands(dense_route, positions):
    """Navigation command at each position, from the planner VadAgent uses."""
    from team_code.planner import RoutePlanner
    route = [([r['location'][k] for k in 'xyz'], r['road_option']) for r in dense_route]
    planner = RoutePlanner(4., 50.)

    class Option(int):
        value = property(int)
    for i in downsample(route):
        planner.route.append((np.array(route[i][0][:2]), Option(route[i][1])))
    return [int(planner.run_step(np.asarray(p[:2], dtype=float))[1]) for p in positions]


def command_index(command):
    """Zero-based index, as in the loader's command2hot."""
    return (4 if command < 0 else command) - 1


def source_actor(a):
    box = a['bounding_box']
    return {'id': a['id'], 'type': a['type'], 'location': a['location'], 'rotation': a['rotation_degrees'],
            'velocity': list(_xyz(a['velocity_mps']).values()), 'box': box}


def trace_actor(a, boxes):
    return {'id': a['id'], 'type': a['type'], 'location': a['transform']['location'],
            'rotation': a['transform']['rotation'], 'velocity': a['velocity'], 'box': boxes[a['id']]}


def _labels(actors, ego, world2lidar):
    rows = []
    for a in actors:
        loc, rot, box = _xyz(a['location']), _rot(a['rotation']), a['box']
        if (a['id'] == ego['id'] or not a['type'].startswith(('vehicle.', 'walker.pedestrian.')) or
                abs(loc['z'] - _xyz(ego['location'])['z']) > MAX_HEIGHT_DIFFERENCE_M):
            continue
        matrix = carla_transform_matrix(loc, rot)
        center = (matrix @ np.r_[list(_xyz(box['location']).values()), 1.])[:3]
        npc2world = actor_to_mini_world(loc, rot)
        rows.append((a['id'], a['type'], npc2world, predicted_lidar_box(
            world2lidar, npc2world, center, list(_xyz(box['extent']).values()),
            float(np.dot(a['velocity'], matrix[:3, 0])))))
    if len({r[0] for r in rows}) != len(rows):
        raise ValueError('duplicate actor')
    return {'gt_ids': np.array([r[0] for r in rows], dtype=np.int64),
            'gt_names': np.array([r[1] for r in rows], dtype=object),
            'npc2world': np.array([r[2] for r in rows], dtype=float).reshape(-1, 4, 4),
            'gt_boxes': np.array([r[3] for r in rows], dtype=float).reshape(-1, 9),
            'num_points': np.full(len(rows), -1)}


def build_info(*, folder, index, town, specs, ego, actors, sensors, steer, command):
    """One loader record. ``ego`` and ``actors`` come from *_actor above."""
    loc, rot = _xyz(ego['location']), _rot(ego['rotation'])
    imu, speed = [float(v) for v in sensors['IMU']['value']], float(sensors['SPEED']['value']['speed'])
    if len(imu) != 7:
        raise ValueError('unexpected IMU reading')
    extent = _xyz(ego['box']['extent'])
    world2lidar = predicted_mini_world_to_lidar(specs['LIDAR_TOP'], loc, rot)
    cameras = {}
    for name, view in CAMERA_FOLDERS.items():
        calibration = camera_calibration(specs[name])
        cameras[name] = {'cam2ego': np.array(calibration['cam2ego'], dtype=float),
                         'intrinsic': np.array(calibration['intrinsic'], dtype=float),
                         'data_path': '{}/camera/{}/{:05d}.jpg'.format(folder, view, index)}
    return dict({
        'folder': folder, 'town_name': town, 'frame_idx': index, 'command_near': command,
        'ego_yaw': -float(np.nan_to_num(imu[6], nan=np.pi)) + np.pi / 2,
        'ego_translation': np.array([loc['x'], -loc['y'], 0.]),
        'ego_vel': np.array([speed, 0., 0.]), 'ego_accel': np.array([imu[0], -imu[1], imu[2]]),
        'ego_rotation_rate': -np.array(imu[3:6]),
        'ego_size': np.array([extent['y'], extent['x'], extent['z']]) * 2, 'steer': float(steer),
        'sensors': dict(cameras, LIDAR_TOP={'world2lidar': world2lidar, 'lidar2ego': mini_lidar_to_ego(specs['LIDAR_TOP'])}),
    }, **_labels(actors, ego, world2lidar))


def has_target(index, length):
    """Whether the loader gives this frame a complete planning target."""
    return PAST_FRAMES <= index < length - FUTURE_FRAMES


def build_meta(clips, directory):
    """Index for ``use_separated_clip_data``; clips are (file stem, length)."""
    return {'infos_dir_name': str(directory), 'routes_names': [name for name, _ in clips],
            'divide_nums': np.cumsum([length for _, length in clips]).tolist()}
