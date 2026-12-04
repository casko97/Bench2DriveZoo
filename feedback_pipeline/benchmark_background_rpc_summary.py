"""Summarize source-guarded background RPC observations, not full state."""
from collections import Counter, defaultdict


def summarize_background_rpc(records):
    begins, ends, disappearances = {}, {}, defaultdict(list)
    for row in records:
        kind = row.get('kind')
        if kind == 'actor_no_longer_observed':
            actor = row.get('actor') or {}
            if type(actor.get('id')) is int:
                disappearances[actor['id']].append({'frame': row.get('frame'), 'offset': row.get('offset')})
        if kind not in ('background_rpc_begin', 'background_rpc_end'):
            continue
        target = begins if kind.endswith('_begin') else ends
        ident = row.get('call_id')
        if type(ident) is not int or ident in target:
            raise ValueError('invalid or duplicate background RPC call ID')
        target[ident] = row
    entries, counts = [], Counter()
    sources = set()
    for ident in sorted(begins.keys() & ends.keys()):
        begin, end = begins[ident], ends[ident]
        if begin.get('sequence', -1) >= end.get('sequence', -1):
            raise ValueError('background RPC call boundaries are out of order')
        actor_a, actor_b = begin.get('actor') or {}, end.get('actor') or {}
        before_id, after_id = actor_a.get('id'), actor_b.get('id')
        if before_id is not None and after_id is not None and before_id != after_id:
            raise ValueError('background RPC actor ID changed')
        actor_id = before_id if type(before_id) is int else after_id if type(after_id) is int else None
        source = begin.get('source_sha256')
        if (isinstance(source, str) and len(source) == 64 and
                all(char in '0123456789abcdef' for char in source)):
            sources.add(source)
        else:
            counts['missing_or_invalid_source_digest'] += 1
        autopilot, destroy = end.get('autopilot') or {}, end.get('destroy') or {}
        response = destroy.get('response') or {}
        if destroy.get('issued') is not True:
            outcome = 'not_issued'
        elif response == {'value': True, 'type': 'bool'}:
            outcome = 'returned_true'
        elif response == {'value': False, 'type': 'bool'}:
            outcome = 'returned_false'
        else:
            outcome = 'no_boolean_return'
        swallowed = end.get('swallowed_runtime_error')
        frame_a, frame_b = begin.get('frame'), end.get('frame')
        span = frame_b - frame_a if type(frame_a) is int and type(frame_b) is int else None
        same_id = disappearances.get(actor_id, [])
        later = [item for item in same_id if type(item.get('frame')) is int and
                 type(frame_a) is int and item['frame'] >= frame_a]
        item = {'call_id': ident, 'actor_id': actor_id, 'actor_type': actor_a.get('type') or actor_b.get('type'),
                'actor_before': actor_a, 'actor_after': actor_b,
                'frame_before': frame_a, 'frame_after': frame_b, 'frame_span': span,
                'autopilot': autopilot, 'destroy': destroy, 'destroy_outcome': outcome,
                'swallowed_runtime_error': swallowed, 'method_error': end.get('method_error'),
                'matching_disappearance_observations': same_id, 'matching_later_disappearances': later}
        entries.append(item)
        counts['calls'] += 1
        counts['destroy_' + outcome] += 1
        counts['swallowed_runtime_errors'] += swallowed is not None
        counts['method_errors'] += end.get('method_error') is not None
        counts['same_id_has_disappearance_observation'] += bool(same_id)
        counts['same_id_has_later_disappearance'] += bool(later)
        counts['spanned_frames'] += span is not None and span > 0
        counts['unknown_or_negative_frame_spans'] += span is None or span < 0
    return {'scope': 'source-guarded background RPC observation summary', 'replayable_journal': False,
            'counts': dict(counts), 'source_sha256_values': sorted(sources),
            'unmatched_begin_ids': sorted(begins.keys() - ends.keys()),
            'unmatched_end_ids': sorted(ends.keys() - begins.keys()), 'calls': entries,
            'limitations': ['Python-visible RPC returns do not capture hidden simulator or TM state',
                'autopilot calls returning None do not establish server-side controller state',
                'method substitution and extra reads can change thread timing',
                'frame boundaries and sampled actor membership are not atomic',
                'matching IDs correlate observations within this episode, not exact mutation timing',
                'other direct actor and batch operations and ScenarioRunner state are not covered']}
