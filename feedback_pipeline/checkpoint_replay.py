"""Validate the recorded vehicle state of a controlled checkpoint replay."""
import math

FIELDS = {
    'location': (('x', 'y', 'z'), 0.001, 'm'),
    'rotation_degrees': (('pitch', 'yaw', 'roll'), 0.01, 'degrees'),
    'velocity_mps': (('x', 'y', 'z'), 0.001, 'm/s'),
    'acceleration_mps2': (('x', 'y', 'z'), 0.01, 'm/s²'),
    'angular_velocity_degps': (('x', 'y', 'z'), 0.01, 'degrees/s'),
}


def compare_frames(source, replay):
    """Compare all recorded vehicle vectors; actor IDs may differ after reload."""
    if not source or len(source) != len(replay):
        raise ValueError('source and replay must contain the same nonzero number of frames')
    maxima = {label: {field: 0.0 for field in FIELDS} for label in ('expert', 'traffic')}
    first = None
    for index, (left, right) in enumerate(zip(source, replay)):
        if set(left) != {'expert', 'traffic'} or set(right) != set(left):
            raise ValueError('expected exactly expert and traffic vehicle states')
        for label in left:
            if left[label]['type'] != right[label]['type']:
                raise ValueError('vehicle blueprints differ')
            for field, (axes, tolerance, _) in FIELDS.items():
                values = []
                for axis in axes:
                    a, b = left[label][field][axis], right[label][field][axis]
                    if not isinstance(a, (int, float)) or not isinstance(b, (int, float)) or not math.isfinite(a) or not math.isfinite(b):
                        raise ValueError('missing or non-finite vehicle state')
                    difference = abs(a - b)
                    if field == 'rotation_degrees':
                        difference = abs((a - b + 180) % 360 - 180)
                    values.append(difference)
                error = max(values)
                maxima[label][field] = max(maxima[label][field], error)
                if error > tolerance and first is None:
                    first = {'frame_offset': index, 'vehicle': label, 'field': field, 'error': error, 'tolerance': tolerance}
    return {'accepted': first is None, 'frame_count': len(source), 'first_difference': first,
            'max_component_errors': maxima,
            'tolerances': {field: {'value': definition[1], 'unit': definition[2]} for field, definition in FIELDS.items()}}
