"""Summarize controlled triggerer continuation observations."""
import math


def summarize_continuations(source, restored, names):
    if not isinstance(source, list) or not source or not isinstance(restored, list) or len(source) != len(restored):
        raise ValueError('continuations must be nonempty and have equal lengths')
    if not isinstance(names, list) or len(names) != 3 or len(set(names)) != 3:
        raise ValueError('expected three distinct trigger names')
    triggerer_equal = [a['triggerer_status'] == b['triggerer_status'] and
                       a['triggerer_state'] == b['triggerer_state'] for a, b in zip(source, restored)]
    distances = [math.dist(a['physics']['states']['expert']['location'], b['physics']['states']['expert']['location'])
                 for a, b in zip(source, restored)]
    first = source[0]['physics']['states']['expert']['location']
    last = source[-1]['physics']['states']['expert']['location']
    first_inactive = all(row['triggerer_state']['blackboard'][names[0]] is False for row in source + restored)
    future_triggered = all(name in rows[-1]['triggerer_state']['triggered_scenarios']
                           for rows in (source, restored) for name in names[1:])
    return {'frames': len(source), 'triggerer_equal_frames': sum(triggerer_equal),
            'physics_equal_frames': sum(a['physics'] == b['physics'] for a, b in zip(source, restored)),
            'provider_equal_frames': sum(a['provider'] == b['provider'] for a, b in zip(source, restored)),
            'max_expert_position_error_m': max(distances), 'expert_displacement_m': math.dist(first, last),
            'source_triggered_scenarios': source[-1]['triggerer_state']['triggered_scenarios'],
            'reconstructed_triggered_scenarios': restored[-1]['triggerer_state']['triggered_scenarios'],
            'completed_first_scenario_remained_inactive': first_inactive,
            'both_future_scenarios_triggered': future_triggered}


def summarize_drive_distance(source, restored):
    if not isinstance(source, list) or not source or not isinstance(restored, list) or len(source) != len(restored):
        raise ValueError('continuations must be nonempty and have equal lengths')
    def first_success(rows):
        return next((index for index, row in enumerate(rows) if row['drive_distance']['status'] == 'SUCCESS'), None)
    return {'drive_distance_equal_frames': sum(a['drive_distance'] == b['drive_distance']
                                               for a, b in zip(source, restored)),
            'drive_distance_first_success_frame': first_success(source),
            'restored_drive_distance_first_success_frame': first_success(restored)}


def summarize_scenario_timeout(source, restored):
    if not isinstance(source, list) or not source or not isinstance(restored, list) or len(source) != len(restored):
        raise ValueError('continuations must be nonempty and have equal lengths')
    def semantic(row):
        return {key: value for key, value in row['scenario_timeout'].items() if key != 'elapsed_seconds'}
    def first_success(rows):
        return next((index for index, row in enumerate(rows) if row['scenario_timeout']['status'] == 'SUCCESS'), None)
    errors = []
    for left, right in zip(source, restored):
        values = (left['scenario_timeout']['elapsed_seconds'], right['scenario_timeout']['elapsed_seconds'])
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in values):
            raise ValueError('timeout elapsed times must be finite')
        errors.append(abs(values[0] - values[1]))
    return {'timeout_semantic_equal_frames': sum(semantic(a) == semantic(b) for a, b in zip(source, restored)),
            'max_timeout_elapsed_error_seconds': max(errors),
            'timeout_first_success_frame': first_success(source),
            'restored_timeout_first_success_frame': first_success(restored)}


def summarize_timeout_criterion(source, restored):
    if not isinstance(source, list) or not source or not isinstance(restored, list) or len(source) != len(restored):
        raise ValueError('continuations must be nonempty and have equal lengths')
    def semantic(row):
        criterion = row['timeout_criterion']
        return {**{key: value for key, value in criterion.items() if key != 'events'},
                'events': [{key: value for key, value in event.items() if key != 'frame'}
                           for event in criterion['events']]}
    def first_event(rows):
        return next((index for index, row in enumerate(rows) if row['timeout_criterion']['events']), None)
    return {'criterion_semantic_equal_frames': sum(semantic(a) == semantic(b) for a, b in zip(source, restored)),
            'criterion_first_event_frame': first_event(source),
            'restored_criterion_first_event_frame': first_event(restored),
            'source_events': source[-1]['timeout_criterion']['events'],
            'restored_events': restored[-1]['timeout_criterion']['events']}


def summarize_scenario_sequence(source, restored):
    if not isinstance(source, list) or not source or not isinstance(restored, list) or len(source) != len(restored):
        raise ValueError('continuations must be nonempty and have equal lengths')
    def first_end(rows):
        return next((index for index, row in enumerate(rows) if row['scenario_sequence']['end_status'] == 'RUNNING'), None)
    return {'scenario_sequence_equal_frames': sum(a['scenario_sequence'] == b['scenario_sequence']
                                                   for a, b in zip(source, restored)),
            'scenario_end_first_frame': first_end(source),
            'restored_scenario_end_first_frame': first_end(restored),
            'source_final_scenario_sequence': source[-1]['scenario_sequence'],
            'restored_final_scenario_sequence': restored[-1]['scenario_sequence']}


def summarize_linked_start(source, restored, route_variable):
    if not isinstance(source, list) or not source or not isinstance(restored, list) or len(source) != len(restored):
        raise ValueError('continuations must be nonempty and have equal lengths')
    def stays_ended(rows):
        end = next((index for index, row in enumerate(rows) if row['scenario_sequence']['route_flag'] is False), None)
        if end is None or end + 1 >= len(rows):
            return False
        return (all(row['scenario_sequence']['route_flag'] is False for row in rows[end:]) and
                all(row['triggerer_state']['blackboard'][route_variable] is False for row in rows[end + 1:]))
    return {'source_start_flag_stays_false_after_end': stays_ended(source),
            'restored_start_flag_stays_false_after_end': stays_ended(restored)}


def summarize_route_root(source, restored):
    if not isinstance(source, list) or not source or not isinstance(restored, list) or len(source) != len(restored):
        raise ValueError('continuations must be nonempty and have equal lengths')
    return {'route_root_equal_frames': sum(a['route_root'] == b['route_root'] for a, b in zip(source, restored)),
            'source_final_route_root': source[-1]['route_root'],
            'restored_final_route_root': restored[-1]['route_root']}


def summarize_background_road(source, restored):
    if not isinstance(source, list) or not source or not isinstance(restored, list) or len(source) != len(restored):
        raise ValueError('continuations must be nonempty and have equal lengths')
    errors = []
    for left, right in zip(source, restored):
        values = (left['background_road']['desired_speed'], right['background_road']['desired_speed'])
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in values):
            raise ValueError('desired speeds must be finite')
        errors.append(abs(values[0] - values[1]))
    speeds = [row['background_road']['desired_speed'] for row in source]
    return {'background_road_equal_frames': sum(a['background_road'] == b['background_road']
                                                for a, b in zip(source, restored)),
            'max_desired_speed_error': max(errors), 'source_desired_speed_range': [min(speeds), max(speeds)]}
