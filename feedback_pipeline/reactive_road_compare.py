"""Compare sampled continuations of a controlled reactive-road experiment."""


def summarize(source, reconstructed):
    if not source or len(source) != len(reconstructed):
        raise ValueError('continuations must have equal nonzero lengths')
    fields = ('location', 'rotation', 'velocity', 'angular_velocity', 'acceleration')
    errors = {label: {field: max(abs(a['states'][label][field][i] - b['states'][label][field][i])
                               for a, b in zip(source, reconstructed) for i in range(3))
                      for field in fields} for label in ('expert', 'traffic')}
    return {'exact': source == reconstructed,
            'first_difference': next((i + 1 for i, (a, b) in enumerate(zip(source, reconstructed)) if a != b), None),
            'max_absolute_difference': errors,
            'desired_speed_max_difference': max(abs(a['desired_speed'] - b['desired_speed'])
                                                for a, b in zip(source, reconstructed)),
            'traffic_control_max_difference': max(abs(a['traffic_control'][k] - b['traffic_control'][k])
                                                   for a, b in zip(source, reconstructed)
                                                   for k in ('throttle', 'brake', 'steer')),
            'provider_exact_frames': sum(a['provider'] == b['provider'] for a, b in zip(source, reconstructed)),
            'minimum_center_distance_m': min(row['center_distance_m'] for rows in (source, reconstructed) for row in rows)}
