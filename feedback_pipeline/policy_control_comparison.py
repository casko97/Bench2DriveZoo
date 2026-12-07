"""Compare paired policy commands without treating them as safety labels."""
import math


def compare_policy_controls(source, expert):
    if not isinstance(source, list) or not source or not isinstance(expert, list) or len(source) != len(expert):
        raise ValueError('policy command sequences must be equally sized and nonempty')
    limits = {'throttle': (0., 1.), 'brake': (0., 1.), 'steer': (-1., 1.)}
    for action in source + expert:
        if not isinstance(action, dict):
            raise ValueError('invalid policy command')
        for field, (low, high) in limits.items():
            value = action.get(field)
            if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
                raise ValueError('invalid policy command field: ' + field)
    differences = {field: max(abs(a[field] - b[field]) for a, b in zip(source, expert)) for field in limits}
    return {'paired_ticks': len(source), 'max_absolute_difference': differences,
            'first_different_tick': next((i + 1 for i, (a, b) in enumerate(zip(source, expert))
                                           if any(a[field] != b[field] for field in limits)), None),
            'braking_ticks_over_0_05': {'source': sum(a['brake'] > .05 for a in source),
                                        'expert': sum(a['brake'] > .05 for a in expert)},
            'scope': 'requested commands; not evidence of applied control or a safety assessment'}
