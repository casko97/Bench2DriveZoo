"""Validate frame-aligned controlled navigation observations and compare values."""
import math

# Units: GPS latitude/longitude degrees and altitude meters; IMU acceleration
# m/s², gyro radians/s and compass radians; speed m/s.
TOLERANCES = {'GPS': [1e-9, 1e-9, 1e-4], 'IMU': [1e-5] * 7, 'SPEED': [1e-5]}


def load_navigation_frames(frames):
    values = []
    for frame in frames:
        nav = frame.policy_context.get('navigation')
        if not isinstance(nav, dict) or set(nav) != set(TOLERANCES):
            raise ValueError('missing navigation sensor observations')
        row = {}
        for name, tolerance in TOLERANCES.items():
            data = nav[name]
            if not isinstance(data, dict) or data.get('frame') != frame.frame_number:
                raise ValueError('{} frame missing or unsynchronized'.format(name))
            samples = data.get('values')
            if (not isinstance(samples, list) or len(samples) != len(tolerance) or
                    any(type(value) not in (float, int) or not math.isfinite(value) for value in samples)):
                raise ValueError('{} observation is invalid'.format(name))
            row[name] = samples
        values.append(row)
    return values


def compare_navigation(source, replay):
    if not source or len(source) != len(replay):
        raise ValueError('navigation sequences must have the same nonzero length')
    maxima = {name: [0.] * len(values) for name, values in TOLERANCES.items()}
    first = None
    exact = True
    for index, (left, right) in enumerate(zip(source, replay)):
        if set(left) != set(TOLERANCES) or set(right) != set(TOLERANCES):
            raise ValueError('navigation sensors differ')
        for name, limits in TOLERANCES.items():
            if len(left[name]) != len(limits) or len(right[name]) != len(limits):
                raise ValueError('navigation component counts differ')
            for component, (a, b, limit) in enumerate(zip(left[name], right[name], limits)):
                if type(a) not in (int, float) or type(b) not in (int, float) or not math.isfinite(a) or not math.isfinite(b):
                    raise ValueError('invalid navigation component')
                difference = abs(a - b)
                maxima[name][component] = max(maxima[name][component], difference)
                exact = exact and difference == 0
                if first is None and difference > limit:
                    first = {'frame_index': index, 'sensor': name, 'component': component,
                             'error': difference, 'tolerance': limit}
    return {'accepted': first is None, 'exact': exact, 'first_difference': first,
            'max_absolute_component_errors': maxima, 'tolerances': TOLERANCES}
