"""Seeded navigation schedule for controlled root reconstruction experiments."""
import copy
import math

SCHEMA = 'controlled-root-navigation-plan-v1'


def navigation_plan():
    import checkpoint_navigation_experiment as backend
    return {'schema': SCHEMA, 'spawn_after_tick': 5, 'first_capture_tick': 6,
            'config': backend.validate_navigation_config(backend.navigation_config())}


def validate_navigation_plan(value, prefix_ticks, selected_ticks):
    import checkpoint_navigation_experiment as backend
    if (not isinstance(value, dict) or set(value) != {'schema', 'spawn_after_tick', 'first_capture_tick', 'config'} or
            value.get('schema') != SCHEMA or type(value.get('spawn_after_tick')) is not int or
            value['spawn_after_tick'] != 5 or type(value.get('first_capture_tick')) is not int or
            value['first_capture_tick'] != 6 or type(prefix_ticks) is not int or type(selected_ticks) is not int or
            not value['spawn_after_tick'] < value['first_capture_tick'] <= selected_ticks < prefix_ticks):
        raise ValueError('unsupported controlled root navigation plan')
    backend.validate_navigation_config(value['config'])
    return copy.deepcopy(value)


def validate_source_navigation(value, plan, candidate, prefix_ticks, continuation_ticks):
    count = prefix_ticks - plan['first_capture_tick'] + 1
    frames = value.get('frames') if isinstance(value, dict) else None
    if (not isinstance(value, dict) or value.get('scope') !=
            'controlled GNSS, IMU and synchronously sampled speed; not sensor checkpoint' or
            value.get('config') != plan['config'] or not isinstance(frames, list) or
            len(frames) != count + continuation_ticks):
        raise ValueError('invalid controlled source navigation')
    initial_frame = candidate['frame'] - len(candidate['journal']['frames']) + plan['first_capture_tick']
    for index, row in enumerate(frames):
        frame = initial_frame + index
        if (not isinstance(row, dict) or type(row.get('frame')) is not int or row['frame'] != frame or
                row.get('phase') != ('prefix' if index < count else 'continuation') or
                any(type(row.get(key)) not in (int, float) or not math.isfinite(row[key])
                    for key in ('elapsed_seconds', 'speed_mps', 'snapshot_speed_mps'))):
            raise ValueError('invalid controlled navigation frame')
        for name, length in (('GPS', 3), ('IMU', 7)):
            sample = row.get(name)
            if (not isinstance(sample, dict) or type(sample.get('frame')) is not int or sample['frame'] != frame or
                    not isinstance(sample.get('values'), list) or len(sample['values']) != length or
                    any(type(item) not in (int, float) or not math.isfinite(item) for item in sample['values'])):
                raise ValueError('invalid controlled navigation sample')
    return copy.deepcopy(value)
