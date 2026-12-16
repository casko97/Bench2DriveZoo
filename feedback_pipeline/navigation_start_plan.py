"""Plan a constrained sensor-age experiment from observed source callbacks."""
from .navigation_lifecycle_audit import audit_navigation_lifecycle


def plan_navigation_start(bundle, candidate_target_frame, setup_first_frame, setup_last_frame):
    candidate = bundle.get('candidate_frame')
    if (bundle.get('settings', {}).get('sensor_lifecycle_trace') is not True or
            any(type(x) is not int for x in (candidate, candidate_target_frame, setup_first_frame, setup_last_frame))):
        raise ValueError('source navigation lifecycle is unavailable')
    audit = audit_navigation_lifecycle(bundle.get('trace_events', []), candidate)
    sensors = audit['sensors']
    for tag in ('GPS', 'IMU'):
        row = sensors[tag]
        if (row['status'] != 'observed' or row['frame_gaps'] or
                row['last_callback_frame'] != candidate or
                row['callback_count'] != candidate - row['first_callback_frame'] + 1 or
                row['registration_context']['frame'] != row['first_callback_frame'] - 1 or
                row.get('attributes', {}).get('sensor_tick') != '0.0' or
                row['attributes'].get('noise_seed') != ('0' if tag == 'GPS' else '1')):
            raise ValueError('unsupported {} lifecycle or sensor attributes'.format(tag))
    first = sensors['GPS']['first_callback_frame']
    if sensors['IMU']['first_callback_frame'] != first:
        raise ValueError('navigation sensor startup frames differ')
    target_first = candidate_target_frame + first - candidate
    target_spawn = target_first - 1
    if not setup_first_frame <= target_spawn < setup_last_frame:
        raise ValueError('recorded sensor startup is outside the available setup prefix')
    return {'source_first_frame': first, 'source_candidate_frame': candidate,
            'target_spawn_frame': target_spawn, 'expected_target_first_frame': target_first,
            'expected_candidate_callback_count': sensors['GPS']['callback_count'],
            'runtime_sensor_tick': '0.0', 'training_ready': False,
            'scope': 'observed callback-age alignment hypothesis; not restored simulator RNG state'}
