"""Compare aligned controlled source and expert observations, without safety judgment."""
import math


def compare_continuations(source_frames, expert_rows):
    if len(source_frames) < 2 or len(source_frames) != len(expert_rows):
        raise ValueError('aligned source and expert observations are required')
    distances, controls = [], []
    timestamps = []
    source_brake_ticks = expert_brake_ticks = 0
    source_controls_completed_from_observation = 0
    source_positions, expert_positions = [], []
    for index, (frame, row) in enumerate(zip(source_frames, expert_rows)):
        if row.get('offset') != index or row.get('source_frame') != frame.frame_number:
            raise ValueError('source and expert observations are not aligned')
        timestamp = row.get('simulation_time_seconds')
        if (type(timestamp) not in (int, float) or not math.isfinite(timestamp) or
                timestamps and timestamp <= timestamps[-1]):
            raise ValueError('invalid expert observation timestamps')
        timestamps.append(timestamp)
        try:
            source = frame.policy_context['sampled_simulation']['states']['expert']['location']
            expert = row['state']['states']['expert']['location']
            if len(source) != 3 or len(expert) != 3 or any(
                    type(value) not in (int, float) or not math.isfinite(value) for value in source + expert):
                raise ValueError('invalid ego positions')
            if index:
                source_control = source_frames[index - 1].policy_context['action_for_next_tick']
                expert_control = row['control_applied']
                if any(key not in source_control for key in ('steer', 'throttle', 'brake')):
                    # Some controlled probes record only non-default command fields.
                    # Use the next sampled CARLA control after verifying all supplied fields.
                    applied = frame.policy_context['sampled_simulation']['ego_control']
                    for key in ('steer', 'throttle', 'brake'):
                        if key in source_control and not math.isclose(source_control[key], applied[key], abs_tol=1e-6):
                            raise ValueError('source command does not match the next observed control')
                    source_control = {key: source_control.get(key, applied[key])
                                      for key in ('steer', 'throttle', 'brake')}
                    source_controls_completed_from_observation += 1
                diffs = {}
                for key in ('steer', 'throttle', 'brake'):
                    a, b = source_control[key], expert_control[key]
                    if any(type(value) not in (int, float) or not math.isfinite(value) for value in (a, b)):
                        raise ValueError('invalid policy controls')
                    diffs[key] = abs(a - b)
                controls.append(diffs)
                source_brake_ticks += source_control['brake'] > .05
                expert_brake_ticks += expert_control['brake'] > .05
        except (KeyError, TypeError, AttributeError) as exc:
            raise ValueError('incomplete continuation observation') from exc
        source_positions.append(source)
        expert_positions.append(expert)
        distances.append(math.dist(source, expert))
    max_index = max(range(len(distances)), key=distances.__getitem__)
    return {'source_displacement_m': math.dist(source_positions[0], source_positions[-1]),
            'expert_displacement_m': math.dist(expert_positions[0], expert_positions[-1]),
            'final_position_distance_m': distances[-1], 'max_position_distance_m': distances[max_index],
            'max_position_distance_time_seconds': timestamps[max_index] - timestamps[0],
            'source_brake_ticks': source_brake_ticks, 'expert_brake_ticks': expert_brake_ticks,
            'source_controls_completed_from_observation': source_controls_completed_from_observation,
            'max_absolute_control_difference': {key: max(row[key] for row in controls)
                                                 for key in ('steer', 'throttle', 'brake')},
            'compared_ticks': len(controls)}
