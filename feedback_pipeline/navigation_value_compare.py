"""Compare frame-aligned recorded navigation values."""
import math


def compare_navigation_values(source_rows, target_rows, candidate):
    if type(candidate) is not int:
        raise ValueError('invalid candidate frame')
    source = {}
    for row in source_rows:
        frame = row.get('frame_number')
        if type(frame) is not int or frame in source:
            raise ValueError('invalid or duplicate source frame')
        source[frame] = row.get('policy_context', {}).get('sensor_values', {})
    seen, rows = set(), []
    for row in target_rows:
        frame = row.get('original_source_frame')
        if type(frame) is not int or frame in seen or frame not in source:
            raise ValueError('target frame missing or ambiguous in source')
        seen.add(frame)
        errors = {}
        for name, size in (('GPS', 3), ('IMU', 7)):
            a = source[frame].get(name, {})
            b = row.get('navigation', {}).get(name, {})
            x, y = a.get('value'), b.get('values')
            if (a.get('frame') != frame or b.get('frame') != row.get('target_frame') or
                    not isinstance(x, list) or not isinstance(y, list) or len(x) != size or len(y) != size or
                    any(type(v) not in (int, float) or not math.isfinite(v) for v in x+y)):
                raise ValueError('missing or invalid {} value'.format(name))
            errors[name] = [abs(i-j) for i, j in zip(x, y)]
        rows.append({'source_frame': frame, 'target_frame': row['target_frame'], 'absolute_errors': errors})
    if not rows:
        raise ValueError('no navigation observations')
    return {'samples': len(rows), 'samples_through_candidate': sum(row['source_frame'] <= candidate for row in rows),
            'exact_matches': {name: sum(not any(row['absolute_errors'][name]) for row in rows) for name in ('GPS', 'IMU')},
            'exact_matches_through_candidate': {name: sum(not any(row['absolute_errors'][name]) for row in rows
                if row['source_frame'] <= candidate) for name in ('GPS', 'IMU')},
            'max_absolute_errors': {name: [max(row['absolute_errors'][name][i] for row in rows)
                                           for i in range(size)] for name, size in (('GPS', 3), ('IMU', 7))},
            'frames': rows}
