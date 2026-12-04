"""Summarize parked-spawn method observations, not CARLA batch responses."""
from collections import Counter


def _ids(value):
    if not isinstance(value, dict) or value.get('truncated') is not False:
        return None
    items, count = value.get('items'), value.get('count')
    if not isinstance(items, list) or type(count) is not int or count != len(items):
        return None
    if any(type(ident) is not int for ident in items) or len(set(items)) != len(items):
        return None
    return set(items)


def summarize_parked_spawns(records):
    begins, ends = {}, {}
    for row in records:
        kind = row.get('kind')
        if kind not in ('parked_spawn_begin', 'parked_spawn_end'):
            continue
        target = begins if kind.endswith('_begin') else ends
        ident = row.get('call_id')
        if type(ident) is not int or ident in target:
            raise ValueError('invalid or duplicate parked call ID')
        target[ident] = row
    entries, counts = [], Counter()
    for ident in sorted(begins.keys() & ends.keys()):
        before, after = begins[ident], ends[ident]
        if before.get('sequence', -1) >= after.get('sequence', -1):
            raise ValueError('parked call boundaries are out of order')
        left, right = before.get('observation') or {}, after.get('observation') or {}
        ids_before, ids_after = _ids(left.get('parked_actor_ids')), _ids(right.get('parked_actor_ids'))
        delta = sorted(ids_after - ids_before) if ids_before is not None and ids_after is not None else None
        slots_before, slots_after = left.get('available_slots') or {}, right.get('available_slots') or {}
        n_before, n_after = slots_before.get('count'), slots_after.get('count')
        slot_delta = n_after - n_before if type(n_before) is int and type(n_after) is int else None
        frame_a, frame_b = before.get('frame'), after.get('frame')
        frame_span = frame_b - frame_a if type(frame_a) is int and type(frame_b) is int else None
        truncated = any(value.get('truncated') is True for value in (
            left.get('parked_actor_ids') or {}, right.get('parked_actor_ids') or {}, slots_before, slots_after))
        item = {'call_id': ident, 'frame_before': frame_a, 'frame_after': frame_b, 'frame_span': frame_span,
                'ego_actor_id': (before.get('request') or {}).get('ego_actor_id'),
                'observed_added_parked_ids': delta, 'available_slot_count_change': slot_delta,
                'truncated': truncated, 'method_error': after.get('method_error')}
        entries.append(item)
        counts['calls'] += 1
        counts['method_errors'] += item['method_error'] is not None
        counts['truncated'] += truncated
        counts['unavailable_id_deltas'] += delta is None
        counts['spanned_frames'] += frame_span is not None and frame_span > 0
        counts['unknown_or_negative_frame_spans'] += frame_span is None or frame_span < 0
    return {'scope': 'parked-vehicle method boundary summary', 'replayable_journal': False,
            'counts': dict(counts), 'unmatched_begin_ids': sorted(begins.keys() - ends.keys()),
            'unmatched_end_ids': sorted(ends.keys() - begins.keys()), 'calls': entries,
            'limitations': ['method observations do not expose raw CARLA batch requests or responses',
                'before and after lists are not atomic and can include unrelated concurrent changes',
                'observed ID or slot changes do not map responses to individual slots',
                'bounded snapshots may prevent complete ID comparisons',
                'other direct batch, destruction and ScenarioRunner state are not covered']}
