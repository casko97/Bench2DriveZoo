"""Validate source-root observations against a restricted lifecycle journal.

This confirms the explicitly sampled adapter requests; it does not establish
that unobserved simulator or ScenarioRunner mutations were intercepted.
"""
import math


def validate_root_lifecycle_evidence(journal, observations):
    if (not isinstance(journal, dict) or journal.get('schema') != 'controlled-tm-lifecycle-speed-prefix-v1' or
            not isinstance(journal.get('initial'), list) or not isinstance(journal.get('tm_config'), dict) or
            not isinstance(journal.get('frames'), list) or not journal['frames'] or
            not isinstance(observations, list) or len(observations) != len(journal['frames'])):
        raise ValueError('invalid lifecycle journal or root observations')
    active = sorted(label for label in journal['initial'] if label in journal['tm_config'])
    if not active or len(active) != len(set(active)):
        raise ValueError('invalid initial road actors')
    two_actor_frames = []
    for index, (frame, row) in enumerate(zip(journal['frames'], observations)):
        if (not isinstance(row, dict) or set(row) != {'tick', 'root_status', 'background'} or
                type(row['tick']) is not int or row['tick'] != index + 1 or row['root_status'] != 'RUNNING'):
            raise ValueError('invalid root observation')
        if not isinstance(frame, dict) or not isinstance(frame.get('events'), list) or not isinstance(frame.get('speed_updates'), list):
            raise ValueError('invalid journal frame')
        for event in frame['events']:
            if not isinstance(event, dict) or event.get('label') not in journal['tm_config']:
                raise ValueError('invalid controlled lifecycle event')
            label, action = event['label'], event.get('action')
            if action == 'spawn' and label not in active:
                active.append(label)
            elif action == 'destroy' and label in active:
                active.remove(label)
            else:
                raise ValueError('inconsistent controlled actor lifecycle')
        active.sort()
        if not 1 <= len(active) <= 2:
            raise ValueError('unsupported controlled actor count')
        if len(active) == 2:
            two_actor_frames.append(index + 1)
        speeds = frame['speed_updates']
        if index == 0:
            if speeds or row['background'] is not None:
                raise ValueError('first root tick must have an inert road adapter')
            continue
        background = row['background']
        if (not isinstance(background, dict) or set(background) != {'status', 'requests', 'lane_actor_counts'} or
                background['status'] != 'RUNNING' or not isinstance(background['requests'], list) or
                not isinstance(background['lane_actor_counts'], dict) or len(background['lane_actor_counts']) != 1 or
                list(background['lane_actor_counts'].values()) != [len(active)] or len(speeds) != len(active) or
                len(background['requests']) != len(active)):
            raise ValueError('invalid background road observation')
        for label, request, speed in zip(active, background['requests'], speeds):
            if (not isinstance(request, dict) or set(request) != {'label', 'desired_speed', 'road_percentage'} or
                    not isinstance(speed, dict) or set(speed) != {'label', 'speed'} or
                    request['label'] != label or speed['label'] != label or
                    any(type(value) not in (int, float) or not math.isfinite(value)
                        for value in (request['desired_speed'], request['road_percentage'], speed['speed'])) or
                    request['desired_speed'] != speed['speed']):
                raise ValueError('background road requests differ from journal')
    return {'ticks': len(observations), 'two_actor_ticks': two_actor_frames,
            'final_traffic_labels': active, 'root_running_ticks': len(observations)}
