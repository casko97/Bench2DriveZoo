"""Compare controlled policy requests with CARLA's next-frame control reading."""
import math


NUMERIC = ('throttle', 'steer', 'brake')
FLAGS = ('hand_brake', 'reverse', 'manual_gear_shift')
FIELDS = NUMERIC + FLAGS + ('gear',)


def observe_control(command_frame, observed_frame, requested, observed, tolerance=1e-5):
    if (type(command_frame) is not int or type(observed_frame) is not int or observed_frame != command_frame + 1 or
            not isinstance(requested, dict) or set(requested) - set(FIELDS) or not isinstance(observed, dict) or
            set(observed) != set(FIELDS) or type(tolerance) not in (int, float) or not math.isfinite(tolerance) or tolerance < 0):
        raise ValueError('invalid control observation or frame association')
    for field in NUMERIC:
        for value in (requested.get(field, 0.), observed[field]):
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError('invalid numeric control')
    for field in FLAGS:
        if type(requested.get(field, False)) is not bool or type(observed[field]) is not bool:
            raise ValueError('invalid control flag')
    if type(observed['gear']) is not int or type(requested.get('gear', 0)) is not int:
        raise ValueError('invalid control gear')
    errors = {field: abs(requested.get(field, 0.) - observed[field]) for field in NUMERIC}
    flag_mismatches = [field for field in FLAGS if requested.get(field, False) != observed[field]]
    # CARLA may advance the gear when automatic shifting is enabled.
    gear_checked = requested.get('manual_gear_shift', False)
    if gear_checked and requested.get('gear', 0) != observed['gear']:
        flag_mismatches.append('gear')
    return {'command_frame': command_frame, 'observed_frame': observed_frame,
            'requested': dict(requested), 'observed': dict(observed), 'absolute_difference': errors,
            'flag_mismatches': flag_mismatches, 'manual_gear_checked': gear_checked,
            'matches': not flag_mismatches and all(value <= tolerance for value in errors.values())}


def summarize_control_observations(rows, tolerance=1e-5):
    if not isinstance(rows, list) or not rows:
        raise ValueError('expected nonempty control observations')
    checked = []
    for index, row in enumerate(rows):
        value = observe_control(row['command_frame'], row['observed_frame'], row['requested'], row['observed'], tolerance)
        if value != row or (index and row['command_frame'] != rows[index - 1]['observed_frame']):
            raise ValueError('control observations are inconsistent or nonconsecutive')
        checked.append(value)
    return {'ticks': len(checked), 'tolerance': tolerance,
            'mismatched_ticks': sum(not row['matches'] for row in checked),
            'first_mismatch_tick': next((i + 1 for i, row in enumerate(checked) if not row['matches']), None),
            'max_absolute_difference': {field: max(row['absolute_difference'][field] for row in checked)
                                        for field in NUMERIC},
            'scope': 'next-frame CARLA control reading; not proof of physics application'}
