"""Combine one explicitly recorded batch with a restricted controlled TM prefix."""
import copy
import math

from .controlled_batch_replay import project as project_batch
from .controlled_tm_settings_journal import SETTINGS, project_lifecycle_settings_speed


def project(capture, batch_records, actors, initial, initial_ids, tm_config, tm_port, derive_lifecycle):
    """Keep the batch between lifecycle and settings; no concurrent events are modeled."""
    if not isinstance(capture, dict) or not isinstance(capture.get('operations'), list) or not isinstance(capture.get('ticks'), list):
        raise ValueError('invalid controlled capture')
    ops, ticks = capture['operations'], capture['ticks']
    filtered = copy.deepcopy(capture)
    filtered['operations'], filtered['ticks'] = [], []
    cursor, marker, auxiliary = 0, None, []
    for index, tick in enumerate(ticks):
        if not isinstance(tick, dict):
            raise ValueError('invalid tick')
        start, end = tick.get('operation_start'), tick.get('operation_end')
        if type(start) is not int or type(end) is not int or start != cursor or end < start or end > len(ops):
            raise ValueError('invalid tick boundaries')
        adjusted = copy.deepcopy(tick)
        adjusted['operation_start'] = len(filtered['operations'])
        phase, aux_speed_seen = 'lifecycle', False
        for sequence in range(start, end):
            row = ops[sequence]
            if not isinstance(row, dict) or row.get('sequence') != sequence:
                raise ValueError('invalid operation sequence')
            name = row.get('operation')
            if name == 'provider_batch':
                if marker is not None or phase != 'lifecycle' or row.get('label') != 'batch_aux':
                    raise ValueError('unsupported batch position')
                if (row.get('arguments') != {'call_id': 0} or row.get('response') != {'returned_none': True} or
                        row.get('error') is not None or row.get('frame_before') != tick.get('frame_before') or
                        row.get('frame_after') != tick.get('frame_before')):
                    raise ValueError('invalid batch marker')
                marker = (index, row)
                phase = 'batch'
            elif (name in ('batch_aux_disable', 'batch_aux_destroy') or
                  (name == 'set_desired_speed' and row.get('label') == 'batch_aux')):
                if (row.get('label') != 'batch_aux' or row.get('error') is not None or
                        row.get('frame_before') != tick.get('frame_before') or
                        row.get('frame_after') != tick.get('frame_before')):
                    raise ValueError('invalid auxiliary operation boundary')
                if name == 'set_desired_speed':
                    if aux_speed_seen:
                        raise ValueError('duplicate auxiliary speed')
                    phase, aux_speed_seen = 'speed', True
                elif phase != 'lifecycle':
                    raise ValueError('auxiliary lifecycle after settings or speed')
                auxiliary.append((index, row))
            else:
                if name == 'set_desired_speed':
                    if aux_speed_seen:
                        raise ValueError('other speed after auxiliary speed')
                    phase = 'speed'
                elif name in SETTINGS:
                    if phase == 'speed':
                        raise ValueError('setting after speed')
                    phase = 'settings'
                elif phase != 'lifecycle':
                    raise ValueError('lifecycle after batch or settings')
                out = copy.deepcopy(row)
                out['sequence'] = len(filtered['operations'])
                filtered['operations'].append(out)
        adjusted['operation_end'] = len(filtered['operations'])
        filtered['ticks'].append(adjusted)
        cursor = end
    if cursor != len(ops) or marker is None:
        raise ValueError('missing batch marker or unreferenced operations')
    begins = [r for r in batch_records if r.get('kind') == 'provider_batch_fix_begin']
    ends = [r for r in batch_records if r.get('kind') == 'provider_batch_fix_end']
    if (len(begins) != 1 or len(ends) != 1 or any(r.get('kind') == 'trace_error' for r in batch_records) or
            begins[0].get('call_id') != 0 or begins[0].get('frame') != marker[1]['frame_before'] or
            ends[0].get('frame') != marker[1]['frame_after']):
        raise ValueError('batch trace does not match marker')
    recipe = project_batch(begins[0], ends[0], allow_autopilot=True)
    commands = recipe['commands']
    if (len(commands) != 2 or not commands[0]['expected_error'] or commands[1]['expected_error'] or
            any(c['blueprint']['autopilot'] is not True or c['blueprint']['traffic_manager_port'] != tm_port
                for c in commands)):
        raise ValueError('expected one blocked and one TM spawn')
    base = project_lifecycle_settings_speed(filtered, actors, initial, initial_ids, tm_config, tm_port, derive_lifecycle)
    if len(base['frames']) != len(ticks):
        raise ValueError('invalid prefix projection')
    base['frames'][marker[0]]['provider_batch'] = recipe
    aux_id = ends[0]['responses']['items'][1]['actor_id'] if auxiliary else None
    disabled, destroyed, disable_sequence = False, False, None
    by_tick = {}
    for index, row in auxiliary:
        if index < marker[0] or row['sequence'] <= marker[1]['sequence'] or destroyed:
            raise ValueError('auxiliary operation outside actor lifetime')
        name, arguments, response = row['operation'], row.get('arguments'), row.get('response')
        if name == 'batch_aux_disable':
            if disabled or arguments != {'actor_id': aux_id, 'enabled': False, 'tm_port': tm_port} or response != {'returned_none': True}:
                raise ValueError('invalid auxiliary disable')
            disabled = True
            disable_sequence = row['sequence']
            by_tick[index] = 'disabled'
        elif name == 'batch_aux_destroy':
            if (not disabled or by_tick.get(index) != 'disabled' or row['sequence'] != disable_sequence + 1 or
                    arguments != {'actor_id': aux_id} or response != {'returned_bool': True}):
                raise ValueError('invalid auxiliary destruction')
            base['frames'][index]['batch_aux_destroy'] = True
            destroyed = True
        else:
            if disabled or not isinstance(arguments, dict) or set(arguments) != {'actor_id', 'speed'} or arguments['actor_id'] != aux_id or response != {'returned_none': True}:
                raise ValueError('invalid auxiliary speed')
            speed = arguments['speed']
            if type(speed) not in (int, float) or not math.isfinite(speed) or not 0 <= speed <= 90:
                raise ValueError('invalid auxiliary speed value')
            base['frames'][index]['batch_aux_speed'] = speed
    if disabled and not destroyed:
        raise ValueError('missing auxiliary destruction')
    base['schema'] = 'controlled-tm-settings-batch-prefix-v2' if auxiliary else 'controlled-tm-settings-batch-prefix-v1'
    base['replayable_benchmark_journal'] = False
    return base
