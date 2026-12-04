"""Restricted controlled lifecycle, TM settings and speed projection."""
import copy
import math

from .controlled_tm_lifecycle_speed_journal import project_lifecycle_speed


SETTINGS = {'update_vehicle_lights': 'enabled', 'vehicle_lane_offset': 'offset',
            'ignore_lights_percentage': 'percentage', 'ignore_signs_percentage': 'percentage'}


def project_lifecycle_settings_speed(capture, actors, initial, initial_ids, tm_config, tm_port, derive_lifecycle):
    """Project explicit settings between lifecycle actions and speed calls."""
    if (not isinstance(capture, dict) or capture.get('schema') != 'controlled-tm-mutation-observations-v2' or
            capture.get('replayable_journal') is not False):
        raise ValueError('unsupported controlled capture')
    ops, ticks = capture.get('operations'), capture.get('ticks')
    if not isinstance(ops, list) or not isinstance(ticks, list) or not ticks:
        raise ValueError('missing operation or tick records')
    filtered = copy.deepcopy(capture)
    filtered['operations'], filtered['ticks'] = [], []
    settings_batches, original_batches, cursor = [], [], 0
    for tick in ticks:
        if not isinstance(tick, dict):
            raise ValueError('invalid tick')
        before, start, end = tick.get('frame_before'), tick.get('operation_start'), tick.get('operation_end')
        if (type(before) is not int or type(start) is not int or type(end) is not int or
                start != cursor or end < start or end > len(ops)):
            raise ValueError('invalid operation boundaries')
        new_tick = copy.deepcopy(tick)
        new_tick['operation_start'] = len(filtered['operations'])
        batch, settings, phase = ops[start:end], [], 'lifecycle'
        for index, row in enumerate(batch, start):
            if (not isinstance(row, dict) or type(row.get('sequence')) is not int or row['sequence'] != index or
                    type(row.get('frame_before')) is not int or type(row.get('frame_after')) is not int or
                    row['frame_before'] != before or row['frame_after'] != before or row.get('error') is not None):
                raise ValueError('invalid operation evidence')
            name = row.get('operation')
            if isinstance(name, str) and name in SETTINGS:
                if phase == 'speed':
                    raise ValueError('TM setting after speed update')
                phase = 'settings'
                key, arguments = SETTINGS[name], row.get('arguments')
                if (not isinstance(arguments, dict) or set(arguments) != {'actor_id', key} or
                        type(arguments['actor_id']) is not int or arguments['actor_id'] < 0 or
                        row.get('response') != {'returned_none': True}):
                    raise ValueError('invalid TM setting evidence')
                value = arguments[key]
                if name == 'update_vehicle_lights':
                    if type(value) is not bool:
                        raise ValueError('invalid lights setting')
                elif (type(value) not in (int, float) or not math.isfinite(value) or
                      not (0 <= value <= 100 if key == 'percentage' else -10 <= value <= 10)):
                    raise ValueError('invalid TM setting value')
                settings.append(row)
            else:
                if name == 'set_desired_speed':
                    phase = 'speed'
                elif phase != 'lifecycle':
                    raise ValueError('lifecycle operation after settings or speed')
                out = copy.deepcopy(row)
                out['sequence'] = len(filtered['operations'])
                filtered['operations'].append(out)
        new_tick['operation_end'] = len(filtered['operations'])
        filtered['ticks'].append(new_tick)
        settings_batches.append(settings)
        original_batches.append(batch)
        cursor = end
    if cursor != len(ops):
        raise ValueError('unreferenced operations')
    base = project_lifecycle_speed(filtered, actors, initial, initial_ids, tm_config, tm_port, derive_lifecycle)
    live, frames = dict(initial_ids), []
    for frame, batch, settings in zip(base['frames'], original_batches, settings_batches):
        for event in frame['events']:
            label = event['label']
            if event['action'] == 'spawn':
                matches = [row for row in batch if row.get('operation') == 'spawn' and row.get('label') == label]
                if len(matches) != 1:
                    raise ValueError('ambiguous spawn observation')
                live[label] = matches[0]['response']['actor_id']
            else:
                del live[label]
        updates, seen = [], set()
        for row in settings:
            label, name, args = row.get('label'), row['operation'], row['arguments']
            if (label not in tm_config or label not in live or live[label] != args['actor_id'] or
                    (label, name) in seen):
                raise ValueError('TM setting actor is absent, duplicated or mismatched')
            seen.add((label, name))
            updates.append({'label': label, 'operation': name, 'value': args[SETTINGS[name]]})
        frames.append({**frame, 'tm_settings': updates})
    return {'schema': 'controlled-tm-lifecycle-settings-speed-prefix-v1',
            'actors': base['actors'], 'initial': base['initial'], 'tm_config': base['tm_config'],
            'frames': frames, 'replayable_benchmark_journal': False}
