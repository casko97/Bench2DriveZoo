"""Summarize observed navigation sensor callbacks through a candidate frame."""


def audit_navigation_lifecycle(events, candidate_frame):
    if type(candidate_frame) is not int or not isinstance(events, list):
        raise ValueError('invalid lifecycle audit inputs')
    output = {}
    errors = [row for row in events if row.get('kind') == 'navigation_sensor_observation_error']
    for tag, kind in (('GPS', 'sensor.other.gnss'), ('IMU', 'sensor.other.imu')):
        registered = [row for row in events if row.get('kind') == 'navigation_sensor_registered' and
                      row.get('tag') == tag and row.get('sensor_type') == kind and
                      type(row.get('registration_context', {}).get('frame')) is int and
                      row['registration_context']['frame'] <= candidate_frame]
        if len(registered) != 1:
            output[tag] = {'status': 'unavailable', 'reason': 'registration missing or ambiguous'}
            continue
        registration = registered[0]
        callbacks = [row for row in events if row.get('kind') == 'navigation_sensor_callback' and
                     row.get('sensor_id') == registration.get('sensor_id') and row.get('tag') == tag and
                     type(row.get('frame')) is int and row['frame'] <= candidate_frame]
        indices = [row.get('callback_index') for row in callbacks]
        frames = [row['frame'] for row in callbacks]
        valid = (bool(callbacks) and indices == list(range(1, len(callbacks) + 1)) and
                 all(b > a for a, b in zip(frames, frames[1:])) and not errors)
        output[tag] = {'status': 'observed' if valid else 'incomplete',
                       'sensor_id': registration.get('sensor_id'), 'attributes': registration.get('attributes'),
                       'registration_context': registration['registration_context'], 'callback_count': len(callbacks),
                       'first_callback_frame': frames[0] if frames else None,
                       'last_callback_frame': frames[-1] if frames else None,
                       'frame_gaps': [{'from': a, 'to': b} for a, b in zip(frames, frames[1:]) if b != a + 1],
                       'indices_contiguous': indices == list(range(1, len(callbacks) + 1))}
    return {'sensors': output, 'observation_error_count': len(errors), 'training_ready': False,
            'limitations': ['callbacks are delivered client observations, not proof of every simulator RNG draw',
                'registration frame is observed after sensor spawn, not an atomic spawn frame',
                'frame gaps may be caused by sensor cadence or missing callbacks',
                'this does not restore sensor RNG state']}
