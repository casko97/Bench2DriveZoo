"""Summarize background method observations without claiming RPC outcomes."""
from collections import Counter, defaultdict


def summarize_background_destruction(records):
    begins, ends, disappearances = {}, {}, defaultdict(list)
    for row in records:
        kind = row.get('kind')
        if kind == 'actor_no_longer_observed':
            actor = row.get('actor') or {}
            if type(actor.get('id')) is int:
                disappearances[actor['id']].append({'frame': row.get('frame'), 'offset': row.get('offset')})
        if kind not in ('background_destroy_begin', 'background_destroy_end'):
            continue
        target = begins if kind.endswith('_begin') else ends
        ident = row.get('call_id')
        if type(ident) is not int or ident in target:
            raise ValueError('invalid or duplicate background call ID')
        target[ident] = row
    entries, counts = [], Counter()
    for ident in sorted(begins.keys() & ends.keys()):
        begin, end = begins[ident], ends[ident]
        if begin.get('sequence', -1) >= end.get('sequence', -1):
            raise ValueError('background call boundaries are out of order')
        before, after = begin.get('actor') or {}, end.get('actor') or {}
        before_id, after_id = before.get('id'), after.get('id')
        if before_id is not None and after_id is not None and before_id != after_id:
            raise ValueError('background call actor ID changed')
        actor_id = before_id if type(before_id) is int else after_id if type(after_id) is int else None
        alive_before, alive_after = before.get('alive'), after.get('alive')
        if alive_before is True and alive_after is False:
            status = 'observed_alive_then_dead'
        elif alive_before is False:
            status = 'already_observed_dead'
        elif alive_before is True and alive_after is True:
            status = 'observed_alive_after'
        else:
            status = 'unknown_liveness'
        frame_a, frame_b = begin.get('frame'), end.get('frame')
        span = frame_b - frame_a if type(frame_a) is int and type(frame_b) is int else None
        entries.append({'call_id': ident, 'actor_id': actor_id, 'actor_type': before.get('type') or after.get('type'),
            'observed_tm_port': begin.get('observed_tm_port'), 'frame_before': frame_a, 'frame_after': frame_b,
            'frame_span': span, 'observed_liveness': status, 'method_error': end.get('method_error'),
            'matching_disappearance_observations': disappearances.get(actor_id, []),
            'observation_errors': {key: value for side, obj in (('before', before), ('after', after))
                                   for key, value in ((side + '_' + k, v) for k, v in obj.items() if k.endswith('_error'))}})
        counts['calls'] += 1
        counts[status] += 1
        counts['method_errors'] += end.get('method_error') is not None
        counts['same_id_has_disappearance_observation'] += bool(disappearances.get(actor_id))
        counts['spanned_frames'] += span is not None and span > 0
        counts['unknown_or_negative_frame_spans'] += span is None or span < 0
    return {'scope': 'background destruction method boundary summary', 'replayable_journal': False,
            'counts': dict(counts), 'unmatched_begin_ids': sorted(begins.keys() - ends.keys()),
            'unmatched_end_ids': sorted(ends.keys() - begins.keys()), 'calls': entries,
            'limitations': ['method boundaries do not capture raw autopilot or destruction RPC responses',
                'the behavior may swallow RuntimeError or ignore a false destroy return',
                'actor liveness reads and sampled actor membership are not atomic',
                'matching IDs only correlate observations within this episode and do not prove exact mutation timing',
                'other direct destruction, batch commands and ScenarioRunner state are not covered']}
