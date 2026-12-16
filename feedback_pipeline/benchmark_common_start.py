"""Conservative comparison of a reconstructed benchmark boundary.

Input rows use BenchmarkTrace's frame and observation schema. Actor and light
IDs are episode-local and must be explicitly mapped by the caller. Sensor
hashes compare exact raw inputs unless verified camera pixels and explicit
tolerances are provided; scenario reconstruction is a separate gate.
"""
import math

from .benchmark_trace import WEATHER_FIELDS

CAMERAS = ('CAM_FRONT', 'CAM_FRONT_LEFT', 'CAM_FRONT_RIGHT', 'CAM_BACK', 'CAM_BACK_LEFT', 'CAM_BACK_RIGHT')
NAVIGATION = ('GPS', 'IMU', 'SPEED')
DEFAULT_TOLERANCES = {'position_m': 0.1, 'rotation_deg': 1.0, 'velocity_mps': 0.1,
                      'angular_velocity_degps': 1.0, 'traffic_light_time_s': 0.1,
                      'gps': 1e-6, 'imu': 0.05, 'speed': 0.1, 'control': 1e-4, 'weather': 0.01}


def _vector(value, name):
    if not isinstance(value, list) or len(value) != 3 or any(
            isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in value):
        raise ValueError('invalid {}'.format(name))
    return value


def _distance(a, b):
    return math.sqrt(sum((x-y)**2 for x, y in zip(a, b)))


def _angle_diff(a, b):
    return max(abs((x-y+180) % 360-180) for x, y in zip(a, b))


def _index(rows, name):
    if not isinstance(rows, list):
        raise ValueError('{} must be a list'.format(name))
    result = {}
    for row in rows:
        if not isinstance(row, dict) or type(row.get('id')) is not int or row['id'] in result:
            raise ValueError('invalid or duplicate {}'.format(name))
        result[row['id']] = row
    return result


def _numbers(value):
    if isinstance(value, dict):
        return [v for k in sorted(value) for v in _numbers(value[k])]
    if isinstance(value, list):
        return [v for item in value for v in _numbers(item)]
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError('sensor value must contain finite numbers')
    return [float(value)]


def _same_structure(a, b):
    if isinstance(a, dict):
        return isinstance(b, dict) and set(a) == set(b) and all(_same_structure(a[k], b[k]) for k in a)
    if isinstance(a, list):
        return isinstance(b, list) and len(a) == len(b) and all(_same_structure(x, y) for x, y in zip(a, b))
    return not isinstance(b, (dict, list))


def compare_common_start(source, target, source_observation, target_observation, actor_mapping, light_mapping,
                         *, radius_m=60.0, tolerances=None, scenario_state_validated=False,
                         camera_images=None, camera_mean_limit=None, camera_tile_limit=None):
    """Reject missing, ambiguous or mismatched evidence; never infer actor identity."""
    limits = dict(DEFAULT_TOLERANCES if tolerances is None else tolerances)
    if set(limits) != set(DEFAULT_TOLERANCES) or any(isinstance(v, bool) or
            not isinstance(v, (int, float)) or not math.isfinite(v) or v < 0 for v in limits.values()):
        raise ValueError('invalid comparison tolerances')
    if isinstance(radius_m, bool) or not isinstance(radius_m, (float, int)) or not math.isfinite(radius_m) or radius_m <= 0:
        raise ValueError('radius_m must be positive and finite')
    if type(scenario_state_validated) is not bool:
        raise ValueError('scenario state validation must be Boolean')
    pixel_mode = camera_images is not None
    if pixel_mode:
        if not isinstance(camera_images, dict) or set(camera_images) != set(CAMERAS):
            raise ValueError('camera images must contain all six cameras')
        for value in (camera_mean_limit, camera_tile_limit):
            if type(value) not in (float, int) or not math.isfinite(value) or not 0 <= value <= 255:
                raise ValueError('pixel comparison needs finite limits in [0, 255]')
    elif camera_mean_limit is not None or camera_tile_limit is not None:
        raise ValueError('camera limits require images')
    errors, actor_results, sensor_results = [], [], {}
    camera_details = {}
    a, b = _index(source.get('actors'), 'source actors'), _index(target.get('actors'), 'target actors')
    if not isinstance(source.get('failures'), list) or not isinstance(target.get('failures'), list) or source['failures'] or target['failures']:
        errors.append('world observation reported or omitted actor read failures')
    if any(not isinstance(row.get('type'), str) or not row['type'] for row in list(a.values()) + list(b.values())):
        raise ValueError('actor type is missing')
    if source.get('end_frame') != source.get('frame') or target.get('end_frame') != target.get('frame'):
        errors.append('world observation spans multiple frames or lacks frame bounds')
    if source_observation.get('frame') != source.get('frame') or target_observation.get('frame') != target.get('frame'):
        errors.append('policy observation does not match world frame')
    source_ego, target_ego = source.get('ego_id'), target.get('ego_id')
    if source_ego not in a or target_ego not in b:
        raise ValueError('ego missing from frame')
    if not isinstance(actor_mapping, dict) or len(set(actor_mapping.values())) != len(actor_mapping):
        raise ValueError('actor mapping must be one-to-one')
    if actor_mapping.get(source_ego) != target_ego:
        errors.append('ego mapping differs')
    origin = _vector(a[source_ego]['transform']['location'], 'ego location')
    for source_id, row in a.items():
        if source_id != source_ego and not row.get('type', '').startswith(('vehicle.', 'walker.pedestrian.')):
            continue
        if source_id != source_ego and _distance(origin, _vector(row['transform']['location'], 'actor location')) > radius_m:
            continue
        target_id = actor_mapping.get(source_id)
        other = b.get(target_id)
        item = {'source_id': source_id, 'target_id': target_id}
        if other is None:
            item['error'] = 'mapped target actor missing'
            errors.append('actor {} is missing'.format(source_id))
        else:
            transform_a, transform_b = row['transform'], other['transform']
            item.update(type_match=row.get('type') == other.get('type'),
                position_m=_distance(_vector(transform_a['location'], 'location'), _vector(transform_b['location'], 'location')),
                rotation_deg=_angle_diff(_vector(transform_a['rotation'], 'rotation'), _vector(transform_b['rotation'], 'rotation')),
                velocity_mps=_distance(_vector(row.get('velocity'), 'velocity'), _vector(other.get('velocity'), 'velocity')),
                angular_velocity_degps=_distance(_vector(row.get('angular_velocity'), 'angular velocity'),
                                                  _vector(other.get('angular_velocity'), 'angular velocity')))
            if not item['type_match'] or any(item[key] > limits[key] for key in
                    ('position_m', 'rotation_deg', 'velocity_mps', 'angular_velocity_degps')):
                errors.append('actor {} differs beyond tolerance'.format(source_id))
        actor_results.append(item)
    control_a, control_b = a[source_ego].get('observed_control'), b[target_ego].get('observed_control')
    controls_match = isinstance(control_a, dict) and isinstance(control_b, dict)
    if controls_match:
        for key in ('steer', 'throttle', 'brake'):
            x, y = control_a.get(key), control_b.get(key)
            if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in (x, y)) or abs(x-y) > limits['control']:
                controls_match = False
        for key in ('reverse', 'hand_brake', 'manual_gear_shift'):
            if type(control_a.get(key)) is not bool or type(control_b.get(key)) is not bool or control_a[key] != control_b[key]:
                controls_match = False
        if type(control_a.get('gear')) is not int or type(control_b.get('gear')) is not int or control_a['gear'] != control_b['gear']:
            controls_match = False
    if not controls_match:
        errors.append('ego observed control is missing or different')
    target_origin = _vector(b[target_ego]['transform']['location'], 'target ego location')
    mapped_targets = {item['target_id'] for item in actor_results if item.get('target_id') is not None}
    for target_id, row in b.items():
        if target_id == target_ego or not row.get('type', '').startswith(('vehicle.', 'walker.pedestrian.')):
            continue
        if _distance(target_origin, _vector(row['transform']['location'], 'target actor location')) <= radius_m and target_id not in mapped_targets:
            errors.append('unexpected nearby target actor {}'.format(target_id))
    lights_a, lights_b = _index(source.get('traffic_lights'), 'source lights'), _index(target.get('traffic_lights'), 'target lights')
    if not isinstance(light_mapping, dict) or len(set(light_mapping.values())) != len(light_mapping):
        raise ValueError('traffic light mapping must be one-to-one')
    light_results = []
    for source_id, light in lights_a.items():
        other_id = light_mapping.get(source_id)
        other = lights_b.get(other_id)
        valid = (other is not None and isinstance(light.get('state'), str) and bool(light['state']) and
                 light.get('state') == other.get('state') and type(light.get('frozen')) is bool and
                 type(other.get('frozen')) is bool and light['frozen'] == other['frozen'])
        if other is not None:
            try:
                valid = valid and light.get('type') == other.get('type') and _distance(
                    _vector(light['transform']['location'], 'light location'),
                    _vector(other['transform']['location'], 'light location')) <= limits['position_m']
                elapsed_a, elapsed_b = float(light['elapsed']), float(other['elapsed'])
                valid = valid and math.isfinite(elapsed_a) and math.isfinite(elapsed_b) and abs(elapsed_a-elapsed_b) <= limits['traffic_light_time_s']
            except (KeyError, TypeError, ValueError):
                valid = False
        if not valid:
            errors.append('traffic light {} differs or is missing'.format(source_id))
        light_results.append({'source_id': source_id, 'target_id': other_id, 'match': valid})
    if set(lights_b) != {light_mapping.get(k) for k in lights_a}:
        errors.append('target traffic light set differs')
    weather_a, weather_b = source.get('weather'), target.get('weather')
    weather_match = isinstance(weather_a, dict) and isinstance(weather_b, dict) and all(
        name in weather_a and name in weather_b and
        all(not isinstance(v, bool) and isinstance(v, (int, float)) and math.isfinite(v)
            for v in (weather_a[name], weather_b[name])) and
        abs(weather_a[name]-weather_b[name]) <= limits['weather'] for name in WEATHER_FIELDS)
    if not weather_match:
        errors.append('weather is missing or different')
    for name in CAMERAS + NAVIGATION:
        left = source_observation.get('sensors', {}).get(name)
        right = target_observation.get('sensors', {}).get(name)
        match = isinstance(left, dict) and isinstance(right, dict)
        if match:
            match = left.get('frame') == source.get('frame') and right.get('frame') == target.get('frame')
        if match and name in CAMERAS:
            digest = left.get('sha256')
            shape, dtype = left.get('shape'), left.get('dtype')
            other_digest = right.get('sha256')
            match = (isinstance(digest, str) and len(digest) == 64 and
                     all(c in '0123456789abcdef' for c in digest) and
                     isinstance(other_digest, str) and len(other_digest) == 64 and
                     all(c in '0123456789abcdef' for c in other_digest) and
                     isinstance(shape, list) and bool(shape) and all(type(v) is int and v > 0 for v in shape) and
                     shape == right.get('shape') and isinstance(dtype, str) and bool(dtype) and dtype == right.get('dtype'))
            if match and pixel_mode:
                from .common_start_camera_pixels import compare_camera_pixels
                camera_details[name] = compare_camera_pixels(camera_images[name], left, right,
                    camera_mean_limit, camera_tile_limit)
                match = camera_details[name]['within_limits']
            elif match:
                match = digest == other_digest
        elif match:
            try:
                if not _same_structure(left['value'], right['value']):
                    raise ValueError('sensor structure differs')
                va, vb = _numbers(left['value']), _numbers(right['value'])
                tolerance = limits[name.lower()]
                match = len(va) == len(vb) and bool(va) and max(abs(x-y) for x, y in zip(va, vb)) <= tolerance
            except (KeyError, TypeError, ValueError):
                match = False
        if not match:
            errors.append('sensor {} missing, unsynchronized or different'.format(name))
        sensor_results[name] = match
    if not scenario_state_validated:
        errors.append('scenario state has not been validated')
    return {'status': 'rejected' if errors else 'accepted', 'reasons': errors,
            'radius_m': radius_m, 'tolerances': limits, 'actors': actor_results, 'traffic_lights': light_results,
            'sensors': sensor_results, 'camera_pixel_comparison': camera_details if pixel_mode else None,
            'ego_control_matches': controls_match, 'weather_matches': weather_match,
            'scenario_state_validated': scenario_state_validated,
            'limitations': [('pixel thresholds are caller-selected and do not prove semantic or policy equivalence' if pixel_mode
                             else 'camera hashes require exact raw image equality'),
                'actor and light mappings and scenario validation are supplied by the caller',
                'comparison of observed fields does not prove hidden simulator state']}
