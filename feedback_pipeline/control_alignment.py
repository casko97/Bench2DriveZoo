"""Compare saved policy commands with the next observed ego control."""
import math


def compare_observed_controls(frames, tolerance=1e-5, *, command_key='policy_command'):
    """Summarize adjacent-frame comparisons without inferring causal application."""
    if (isinstance(tolerance, bool) or not isinstance(tolerance, (float, int)) or
            not math.isfinite(tolerance) or tolerance < 0):
        raise ValueError('tolerance must be finite and nonnegative')
    if len(frames) < 2:
        raise ValueError('at least two frames are required')
    keys = ('steer', 'throttle', 'brake')
    maxima = {key: 0.0 for key in keys}
    mismatches = []
    for previous, current in zip(frames, frames[1:]):
        if (any(type(value) not in (int, float) or not math.isfinite(value) for value in
                (previous.simulation_time_seconds, current.simulation_time_seconds)) or
                current.frame_number != previous.frame_number + 1 or
                current.simulation_time_seconds <= previous.simulation_time_seconds):
            raise ValueError('frames must be consecutive and time ordered')
        try:
            command = previous.policy_context[command_key]
            observed = current.policy_context['ego_control_observed']
            differences = {}
            for key in keys:
                a, b = command[key], observed[key]
                if any(type(value) not in (int, float) or not math.isfinite(value) for value in (a, b)):
                    raise ValueError('controls must be finite numbers')
                differences[key] = abs(a - b)
                maxima[key] = max(maxima[key], differences[key])
        except (KeyError, TypeError, AttributeError) as exc:
            raise ValueError('frame lacks policy command or observed control') from exc
        if any(delta > tolerance for delta in differences.values()):
            mismatches.append({'command_frame': previous.frame_number,
                               'observed_frame': current.frame_number,
                               'absolute_differences': differences})
    return {'compared_pairs': len(frames) - 1, 'tolerance': tolerance,
            'mismatched_pairs': len(mismatches), 'max_absolute_difference': maxima,
            'mismatches': mismatches,
            'interpretation': 'next observed control comparison; not proof of applied control'}
