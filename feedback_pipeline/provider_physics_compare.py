"""Compare sampled same-episode vehicle and provider observations."""
import math


def compare(original, restored):
    fields = ('location', 'rotation', 'velocity', 'angular_velocity', 'acceleration')
    for field in fields:
        for sample in (original[field], restored[field]):
            if (not isinstance(sample, list) or len(sample) != 3 or
                    any(type(value) not in (int, float) or not math.isfinite(value) for value in sample)):
                raise ValueError('invalid sampled vector: {}'.format(field))
    maximum = {field: max(abs(a - b) for a, b in zip(original[field], restored[field])) for field in fields}
    return {'exact': original == restored, 'max_absolute_difference': maximum,
            'control_equal': original['control'] == restored['control'],
            'provider_equal': original['provider'] == restored['provider']}
