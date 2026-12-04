"""Compare captured speed-boundary inputs to their observed TM commands."""
from .background_speed_state import restore_speed_state


class _Actor:
    def __init__(self, ident):
        self.id = ident


class _Manager:
    def __init__(self):
        self.calls = []

    def set_desired_speed(self, actor, speed):
        self.calls.append([actor.id, speed])


def compare_speed_trace(records, behavior_class, expected_source_sha256):
    active, completed, seen, errors = {}, [], set(), []
    for row in records:
        kind = row.get('kind')
        thread = row.get('thread_id')
        if kind == 'background_speed_begin':
            ident = row.get('call_id')
            if type(thread) is not int or type(ident) is not int or ident in seen or thread in active:
                raise ValueError('invalid, duplicate or overlapping speed boundary')
            seen.add(ident)
            if row.get('source_sha256') != expected_source_sha256:
                raise ValueError('speed method source hash does not match')
            active[thread] = {'begin': row, 'tm_calls': [], 'tm_pending': {}}
        elif kind == 'background_speed_end':
            if thread not in active or active[thread]['begin'].get('call_id') != row.get('call_id'):
                raise ValueError('unmatched speed end')
            entry = active.pop(thread)
            entry['end'] = row
            completed.append(entry)
        elif kind == 'background_tm_begin' and thread in active:
            entry = active[thread]
            ident = row.get('call_id')
            if type(ident) is not int or ident in entry['tm_pending']:
                raise ValueError('invalid or duplicate TM call within speed boundary')
            entry['tm_pending'][ident] = row
            entry['tm_calls'].append(row)
        elif kind == 'background_tm_end' and thread in active:
            entry = active[thread]
            ident = row.get('call_id')
            if ident not in entry['tm_pending']:
                raise ValueError('unmatched TM end within speed boundary')
            begin = entry['tm_pending'].pop(ident)
            if begin.get('method') != row.get('method'):
                raise ValueError('TM method changed within boundary')
            if row.get('method_error') is not None:
                errors.append({'speed_call_id': entry['begin']['call_id'], 'tm_call_id': ident,
                               'error': row['method_error']})
    if active:
        raise ValueError('unmatched speed begin')
    results = []
    for entry in completed:
        begin, end, rows = entry['begin'], entry['end'], entry['tm_calls']
        if entry['tm_pending']:
            raise ValueError('unmatched TM begin within speed boundary')
        if end.get('method_error') is not None:
            errors.append({'speed_call_id': begin['call_id'], 'error': end['method_error']})
        state = begin.get('state')
        if not isinstance(state, dict) or not isinstance(state.get('actors'), list):
            raise ValueError('missing captured speed state')
        source_ids = [item['source_actor_id'] for item in state['actors']]
        mapped = {ident: _Actor(ident + 1000000) for ident in source_ids}
        reverse = {actor.id: ident for ident, actor in mapped.items()}
        restored = object.__new__(behavior_class)
        restored._tm = _Manager()
        restore_speed_state(restored, state, mapped)
        restored._set_actors_speed()
        replayed = [[reverse[ident], speed] for ident, speed in restored._tm.calls]
        observed = []
        for row in rows:
            args = row.get('args')
            if (row.get('method') != 'set_desired_speed' or not isinstance(args, list) or len(args) != 2 or
                    not isinstance(args[0], dict) or set(args[0]) != {'actor_id'} or row.get('kwargs') != {}):
                raise ValueError('unexpected TM call inside speed boundary')
            observed.append([args[0]['actor_id'], args[1]])
        a, b = begin.get('frame'), end.get('frame')
        results.append({'call_id': begin['call_id'], 'frame_before': a, 'frame_after': b,
                        'actor_count': len(source_ids), 'observed': observed, 'replayed': replayed,
                        'matched': observed == replayed})
    return {'scope': 'offline reproduction of speed commands from captured method-boundary inputs',
            'replayable_checkpoint': False, 'boundaries': len(results),
            'commands_compared': sum(len(row['observed']) for row in results),
            'mismatched_boundaries': sum(not row['matched'] for row in results),
            'method_errors': errors, 'results': results,
            'limitations': ['offline fake actors and manager, no simulator or Traffic Manager replay',
                'matches only _set_actors_speed inputs and Python-visible commands',
                'snapshot and frame reads are not atomic and instrumentation can affect scheduling',
                'does not restore preceding update steps or other ScenarioRunner state']}
