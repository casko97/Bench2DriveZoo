"""Project observed TM settings for a diagnostic fresh-manager comparison.

This is not a replay journal: hidden TM state, unobserved calls, actor
registration and ordering with respect to the candidate snapshot are absent.
"""
import math

BOOL_METHODS = {'auto_lane_change', 'update_vehicle_lights'}
NUMBER_METHODS = {'distance_to_leading_vehicle', 'ignore_lights_percentage',
                  'ignore_signs_percentage', 'set_desired_speed', 'vehicle_lane_offset'}


def project_settings(records, candidate_frame, actor_ids):
    if type(candidate_frame) is not int or any(type(i) is not int for i in actor_ids):
        raise ValueError('invalid candidate frame or actor IDs')
    pending, latest = {}, {}
    for row in records:
        kind = row.get('kind')
        if kind == 'background_tm_begin':
            call_id = row.get('call_id')
            if call_id in pending:
                raise ValueError('duplicate TM call id')
            pending[call_id] = row
        elif kind == 'background_tm_end':
            begin = pending.pop(row.get('call_id'), None)
            if begin is None or row.get('method') != begin.get('method'):
                raise ValueError('unmatched TM call')
            start, end = begin.get('frame'), row.get('frame')
            if type(start) is not int or type(end) is not int or start != end:
                raise ValueError('TM call frame is unavailable or spans frames')
            if start >= candidate_frame or row.get('method_error') is not None:
                continue
            method, args = begin.get('method'), begin.get('args')
            if method not in BOOL_METHODS | NUMBER_METHODS or begin.get('kwargs') != {}:
                raise ValueError('unsupported observed TM operation')
            if not isinstance(args, list) or len(args) != 2 or not isinstance(args[0], dict) or set(args[0]) != {'actor_id'}:
                raise ValueError('invalid observed TM arguments')
            actor_id, value = args[0]['actor_id'], args[1]
            if type(actor_id) is not int:
                raise ValueError('invalid observed actor ID')
            if ((method in BOOL_METHODS and type(value) is not bool) or
                    (method in NUMBER_METHODS and (type(value) not in (int, float) or not math.isfinite(value)))):
                raise ValueError('invalid observed TM setting')
            if actor_id in actor_ids:
                latest[(actor_id, method)] = {'actor_id': actor_id, 'method': method,
                                               'value': value, 'frame': end,
                                               'sequence': row['sequence']}
    if pending:
        raise ValueError('unfinished TM call')
    return sorted(latest.values(), key=lambda item: item['sequence'])
