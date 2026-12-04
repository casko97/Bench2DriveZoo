"""Validate one controlled recorder schema into a limited TM-speed journal.

This does not prove that uninstrumented calls or external mutations were absent.
"""
import math


def _control_valid(requested, observed):
    numbers, flags = ('throttle', 'steer', 'brake'), ('hand_brake', 'reverse', 'manual_gear_shift')
    if not isinstance(requested, dict) or not requested or not isinstance(observed, dict):
        return False
    if set(observed) != set(numbers + flags + ('gear',)):
        return False
    for name in numbers:
        value = observed[name]
        if type(value) not in (int, float) or not math.isfinite(value):
            return False
    if any(type(observed[name]) is not bool for name in flags) or type(observed['gear']) is not int:
        return False
    for name, value in requested.items():
        if name in numbers:
            if (type(value) not in (int, float) or not math.isfinite(value) or
                    abs(observed[name] - value) > 1e-5):
                return False
            if not (-1 <= value <= 1 if name == 'steer' else 0 <= value <= 1):
                return False
        elif name in flags:
            if type(value) is not bool or observed[name] != value:
                return False
        elif name == 'gear':
            if type(value) is not int or observed[name] != value:
                return False
        else:
            return False
    return True


def project_speed_journal(capture, expert_id):
    """Project v2 acknowledged ticks with at most one traffic speed call each."""
    if (not isinstance(capture, dict) or capture.get('schema') != 'controlled-tm-mutation-observations-v2' or
            capture.get('replayable_journal') is not False or type(expert_id) is not int or expert_id < 0):
        raise ValueError('unsupported controlled capture')
    ticks, operations = capture.get('ticks'), capture.get('operations')
    if not isinstance(ticks, list) or not ticks or not isinstance(operations, list):
        raise ValueError('missing captured ticks or operations')
    frames, cursor, previous = [], 0, None
    for tick in ticks:
        if not isinstance(tick, dict):
            raise ValueError('invalid tick')
        before, after = tick.get('frame_before'), tick.get('frame_after')
        start, end = tick.get('operation_start'), tick.get('operation_end')
        if (type(before) is not int or type(after) is not int or after != before + 1 or
                (previous is not None and before != previous) or type(start) is not int or type(end) is not int or
                start != cursor or end < start or end > len(operations) or end - start > 1):
            raise ValueError('invalid tick or operation boundaries')
        batch, control = tick.get('control_batch'), tick.get('requested_control')
        if (not isinstance(batch, dict) or batch.get('error') is not None or
                type(batch.get('actor_id')) is not int or batch.get('actor_id') != expert_id or
                batch.get('requested_control') != control or batch.get('response_errors') != [''] or
                any(type(batch.get(key)) is not int for key in ('frame_before', 'frame_after_response',
                                                               'tick_return', 'frame_after_tick')) or
                batch.get('frame_before') != before or batch.get('frame_after_response') != before or
                batch.get('tick_return') != after or batch.get('frame_after_tick') != after or
                not _control_valid(control, batch.get('observed_control'))):
            raise ValueError('invalid control batch evidence')
        speed = None
        if end > start:
            op = operations[start]
            if (not isinstance(op, dict) or type(op.get('sequence')) is not int or op.get('sequence') != start or
                    op.get('operation') != 'set_desired_speed' or op.get('label') != 'traffic' or
                    type(op.get('frame_before')) is not int or type(op.get('frame_after')) is not int or
                    op.get('frame_before') != before or op.get('frame_after') != before or
                    op.get('response') != {'returned_none': True} or op.get('error') is not None):
                raise ValueError('invalid traffic speed operation')
            arguments = op.get('arguments')
            if not isinstance(arguments, dict) or set(arguments) != {'speed'}:
                raise ValueError('invalid traffic speed arguments')
            speed = arguments['speed']
            if type(speed) not in (int, float) or not math.isfinite(speed) or not 0 <= speed <= 90:
                raise ValueError('invalid traffic speed')
        frames.append({'expert_control': dict(control), 'traffic_desired_speed': speed})
        cursor, previous = end, after
    if cursor != len(operations):
        raise ValueError('unreferenced operations')
    return {'schema': 'controlled-tm-speed-prefix-v1', 'frames': frames,
            'replayable_benchmark_journal': False}
