"""Summarize observed background TM calls without asserting replayability."""
from collections import Counter


def summarize_background_tm(records):
    begins, ends = {}, {}
    for row in records:
        kind = row.get('kind')
        if kind not in ('background_tm_begin', 'background_tm_end'):
            continue
        target = begins if kind.endswith('_begin') else ends
        ident = row.get('call_id')
        if type(ident) is not int or ident < 0 or ident in target:
            raise ValueError('invalid or duplicate background TM call ID')
        target[ident] = row
    counts, methods, actors, entries = Counter(), Counter(), set(), []
    for ident in sorted(begins.keys() & ends.keys()):
        begin, end = begins[ident], ends[ident]
        if begin.get('sequence', -1) >= end.get('sequence', -1):
            raise ValueError('background TM call boundaries are out of order')
        method = begin.get('method')
        if not isinstance(method, str) or not method or method != end.get('method'):
            raise ValueError('background TM method changed or missing')
        args = begin.get('args')
        actor_id = args[0].get('actor_id') if isinstance(args, list) and args and isinstance(args[0], dict) else None
        if type(actor_id) is int:
            actors.add(actor_id)
        else:
            actor_id = None
        a, b = begin.get('frame'), end.get('frame')
        span = b - a if type(a) is int and type(b) is int else None
        counts['calls'] += 1
        counts['method_errors'] += end.get('method_error') is not None
        counts['spanned_frames'] += span is not None and span > 0
        counts['unknown_or_negative_frame_spans'] += span is None or span < 0
        methods[method] += 1
        entries.append({'call_id': ident, 'method': method, 'actor_id': actor_id,
                        'args': args, 'kwargs': begin.get('kwargs'), 'result': end.get('result'),
                        'method_error': end.get('method_error'), 'frame_before': a,
                        'frame_after': b, 'frame_span': span})
    return {'scope': 'background Traffic Manager call observations', 'replayable_journal': False,
            'counts': dict(counts), 'calls_by_method': dict(sorted(methods.items())),
            'actor_ids': sorted(actors), 'unmatched_begin_ids': sorted(begins.keys() - ends.keys()),
            'unmatched_end_ids': sorted(ends.keys() - begins.keys()), 'calls': entries,
            'limitations': ['constructor and other Traffic Manager references are outside the proxy',
                            'returns do not establish hidden controller state or server-side application',
                            'frame observations are not atomic and instrumentation can affect timing',
                            'actor IDs are episode-local and ScenarioRunner state is not captured']}
