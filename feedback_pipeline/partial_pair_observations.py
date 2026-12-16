"""Validate frame-aligned navigation and actor observations for a partial pair."""
import copy
import math

from .openloop_actor_geometry import actor_to_mini_world


def target_observations(sensor_row, actors, ego_state, decision, *, allow_missing_actors=False):
    frame = sensor_row['target_frame']
    navigation = sensor_row.get('navigation')
    if not isinstance(navigation, dict) or set(navigation) != {'GPS', 'IMU'}:
        raise ValueError('reconstructed navigation is missing')
    for name, count in (('GPS', 3), ('IMU', 7)):
        row = navigation[name]
        values = row.get('values')
        if (row.get('frame') != frame or not isinstance(values, list) or len(values) != count or
                any(type(v) not in (int, float) or not math.isfinite(v) for v in values) or
                abs(row['timestamp'] - sensor_row['lidar']['timestamp']) > 1e-5):
            raise ValueError('reconstructed navigation is invalid or out of frame')
    if decision is not None and (decision.get('target_frame') != frame or decision.get('imu') != navigation['IMU']['values']):
        raise ValueError('PDM IMU input differs from captured navigation')
    if actors is None and allow_missing_actors and decision is None:
        return {'navigation': copy.deepcopy(navigation), 'actor_states': None,
                'sampled_forward_speed_mps': None,
                'limitations': ['terminal actor observations and projected speed were not captured']}
    if not isinstance(actors, dict):
        raise ValueError('actor observations are missing')
    if (actors.get('frame') != frame or actors.get('end_frame') != frame or actors.get('failures') or
            abs(actors['elapsed_seconds'] - sensor_row['lidar']['timestamp']) > 1e-5):
        raise ValueError('actor observations are incomplete or out of frame')
    rows = actors.get('actors')
    if not isinstance(rows, list) or len({r['id'] for r in rows}) != len(rows):
        raise ValueError('actor observations are missing or duplicated')
    ego = [r for r in rows if r['id'] == actors['ego_id']]
    if len(ego) != 1:
        raise ValueError('ego actor observation missing or ambiguous')
    for key in ('location', 'rotation', 'velocity', 'angular_velocity', 'acceleration'):
        if (len(ego[0][key]) != 3 or len(ego_state[key]) != 3 or
                any(abs(a-b) > 1e-5 for a, b in zip(ego[0][key], ego_state[key]))):
            raise ValueError('ego actor observation differs from the saved world snapshot')
    if decision is not None:
        actual = {r['id']: r['type'] for r in rows if r['type'].startswith('vehicle.')}
        inputs = decision['policy_diagnostic']['vehicle_inputs']
        observed = {r['id']: r['type'] for r in inputs}
        if len(observed) != len(inputs) or observed != actual:
            raise ValueError('PDM vehicle inputs differ from sampled actors')
    result = copy.deepcopy(rows)
    for row in result:
        location = dict(zip(('x', 'y', 'z'), row['location']))
        rotation = dict(zip(('pitch', 'yaw', 'roll'), row['rotation']))
        row['npc2world_predicted'] = actor_to_mini_world(location, rotation)
    pitch, yaw = map(math.radians, (ego_state['rotation'][0], ego_state['rotation'][1]))
    vx, vy, vz = ego_state['velocity']
    speed = vx * math.cos(pitch) * math.cos(yaw) + vy * math.cos(pitch) * math.sin(yaw) + vz * math.sin(pitch)
    return {'navigation': copy.deepcopy(navigation), 'actor_states': result,
            'sampled_forward_speed_mps': speed,
            'limitations': ['speed is projected from the snapshot, not the benchmark threaded speedometer',
                            'actor boxes and enumeration are read separately from the world snapshot',
                            'actor classes, visibility, point counts and temporal annotations are not assigned']}
