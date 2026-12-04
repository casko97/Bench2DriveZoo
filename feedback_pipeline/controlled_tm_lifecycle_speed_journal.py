"""Project a controlled lifecycle-plus-speed trace, not a benchmark journal."""
import copy
import math


def project_lifecycle_speed(capture, actors, initial, initial_ids, tm_config, tm_port, derive_lifecycle):
    """Use the CARLA lifecycle validator; speed calls must follow each event batch."""
    if (not isinstance(capture, dict) or capture.get('schema') != 'controlled-tm-mutation-observations-v2' or
            capture.get('replayable_journal') is not False):
        raise ValueError('unsupported controlled capture')
    operations, ticks = capture.get('operations'), capture.get('ticks')
    if not isinstance(operations, list) or not isinstance(ticks, list) or not ticks:
        raise ValueError('missing operation or tick records')
    lifecycle_capture = copy.deepcopy(capture)
    lifecycle_capture['operations'] = []
    cursor, filtered_ticks, speed_batches, original_batches = 0, [], [], []
    for tick in ticks:
        if not isinstance(tick, dict):
            raise ValueError('invalid tick')
        before, start, end = tick.get('frame_before'), tick.get('operation_start'), tick.get('operation_end')
        if (type(before) is not int or type(start) is not int or type(end) is not int or
                start != cursor or end < start or end > len(operations)):
            raise ValueError('invalid operation boundaries')
        new_tick = copy.deepcopy(tick)
        new_tick['operation_start'] = len(lifecycle_capture['operations'])
        speed_seen, speeds, batch = False, [], operations[start:end]
        for index, row in enumerate(batch, start):
            if (not isinstance(row, dict) or type(row.get('sequence')) is not int or row['sequence'] != index or
                    type(row.get('frame_before')) is not int or type(row.get('frame_after')) is not int or
                    row['frame_before'] != before or row['frame_after'] != before or row.get('error') is not None):
                raise ValueError('invalid operation evidence')
            if row.get('operation') == 'set_desired_speed':
                speed_seen = True
                if row.get('response') != {'returned_none': True}:
                    raise ValueError('invalid speed response')
                arguments = row.get('arguments')
                if not isinstance(arguments, dict) or set(arguments) != {'actor_id', 'speed'}:
                    raise ValueError('invalid speed arguments')
                speed = arguments['speed']
                if (type(arguments['actor_id']) is not int or arguments['actor_id'] < 0 or
                        type(speed) not in (int, float) or not math.isfinite(speed) or not 0 <= speed <= 90):
                    raise ValueError('invalid speed actor or value')
                speeds.append(row)
            else:
                if speed_seen:
                    raise ValueError('lifecycle operation after speed update')
                filtered = copy.deepcopy(row)
                filtered['sequence'] = len(lifecycle_capture['operations'])
                lifecycle_capture['operations'].append(filtered)
        new_tick['operation_end'] = len(lifecycle_capture['operations'])
        filtered_ticks.append(new_tick)
        speed_batches.append(speeds)
        original_batches.append(batch)
        cursor = end
    if cursor != len(operations):
        raise ValueError('unreferenced operations')
    lifecycle_capture['ticks'] = filtered_ticks
    # This validator checks lifecycle registration/destruction, actor catalog,
    # control-batch acknowledgements, consecutive ticks and resulting actor set.
    lifecycle = derive_lifecycle(lifecycle_capture, actors, initial, initial_ids, tm_config, tm_port)
    if not isinstance(lifecycle, dict) or not isinstance(lifecycle.get('frames'), list) or len(lifecycle['frames']) != len(ticks):
        raise ValueError('invalid lifecycle projection')
    live = dict(initial_ids)
    result = []
    for frame, batch, speed_rows in zip(lifecycle['frames'], original_batches, speed_batches):
        for event in frame['events']:
            label = event['label']
            if event['action'] == 'spawn':
                matching = [row for row in batch if row.get('operation') == 'spawn' and row.get('label') == label]
                if len(matching) != 1 or type(matching[0].get('response', {}).get('actor_id')) is not int:
                    raise ValueError('ambiguous spawn observation')
                live[label] = matching[0]['response']['actor_id']
            elif event['action'] == 'destroy':
                if label not in live:
                    raise ValueError('destruction of absent actor')
                del live[label]
            else:
                raise ValueError('unsupported lifecycle event')
        speeds, seen = [], set()
        for row in speed_rows:
            label, arguments = row.get('label'), row['arguments']
            if (label not in tm_config or label not in live or label in seen or
                    live[label] != arguments['actor_id']):
                raise ValueError('speed update actor is absent, duplicated or mismatched')
            seen.add(label)
            speeds.append({'label': label, 'speed': arguments['speed']})
        result.append({'events': copy.deepcopy(frame['events']), 'speed_updates': speeds,
                       'control': copy.deepcopy(frame['control'])})
    return {'schema': 'controlled-tm-lifecycle-speed-prefix-v1', 'actors': copy.deepcopy(lifecycle['actors']),
            'initial': copy.deepcopy(lifecycle['initial']), 'tm_config': copy.deepcopy(lifecycle['tm_config']),
            'frames': result, 'replayable_benchmark_journal': False}
