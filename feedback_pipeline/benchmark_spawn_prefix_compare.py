"""Compare observed provider single-spawn records before a PDM handoff."""
from collections import defaultdict


def _batch_calls(records, cutoff):
    groups = defaultdict(lambda: {'begin': [], 'end': []})
    for row in records:
        if row.get('kind') in ('batch_rpc_begin', 'batch_rpc_end'):
            groups[row.get('call_id')]['begin' if row['kind'].endswith('_begin') else 'end'].append(row)
    selected, issues, empty = [], [], 0
    for call_id, group in groups.items():
        if len(group['begin']) != 1 or type(group['begin'][0].get('frame')) is not int:
            issues.append({'call_id': call_id, 'reason': 'missing or ambiguous batch start'})
            continue
        begin = group['begin'][0]
        if begin['frame'] > cutoff:
            continue
        if len(group['end']) != 1 or type(group['end'][0].get('frame')) is not int or group['end'][0]['frame'] > cutoff:
            issues.append({'call_id': call_id, 'reason': 'missing, ambiguous or cutoff-spanning batch result'})
            continue
        end = group['end'][0]
        if not isinstance(begin.get('commands'), list) or not isinstance(end.get('responses'), list):
            issues.append({'call_id': call_id, 'reason': 'unsupported commands or responses'})
        elif type(begin.get('do_tick')) is not bool or (end.get('error') is None and
                                                       len(begin['commands']) != len(end['responses'])):
            issues.append({'call_id': call_id, 'reason': 'invalid batch tick flag or response count'})
        elif begin['commands']:
            selected.append((begin, end))
        else:
            empty += 1
    selected.sort(key=lambda pair: pair[0]['sequence'])
    return selected, empty, issues


def _normalize_ports(value):
    if isinstance(value, list):
        return [_normalize_ports(x) for x in value]
    if isinstance(value, dict):
        return {k: ('<tm-port>' if k == 'tm_port' and value.get('type') == 'SetAutopilot'
                    else _normalize_ports(v)) for k, v in value.items()}
    return value


def _has_unsupported(value):
    if isinstance(value, list):
        return any(_has_unsupported(x) for x in value)
    if isinstance(value, dict):
        return value.get('unsupported') is True or any(_has_unsupported(x) for x in value.values())
    return False


def compare_batch_prefix(source_records, target_records, source_first, target_first, source_last, target_last):
    a, ae, ai = _batch_calls(source_records, source_last)
    b, be, bi = _batch_calls(target_records, target_last)
    differences = []
    if len(a) != len(b):
        differences.append({'field': 'nonempty_batch_count', 'source': len(a), 'target': len(b)})
    for i, ((x, xe), (y, ye)) in enumerate(zip(a, b)):
        for label, left, right in (('begin_offset', x['frame']-source_first, y['frame']-target_first),
                                   ('end_offset', xe['frame']-source_first, ye['frame']-target_first),
                                   ('commands', _normalize_ports(x['commands']), _normalize_ports(y['commands'])),
                                   ('do_tick', x.get('do_tick'), y.get('do_tick')),
                                   ('responses', xe['responses'], ye['responses']),
                                   ('error', xe.get('error'), ye.get('error'))):
            if left != right:
                differences.append({'call_index': i, 'field': label, 'source': left, 'target': right})
    return {'source_nonempty_calls': len(a), 'target_nonempty_calls': len(b),
            'source_empty_calls': ae, 'target_empty_calls': be,
            'source_issues': ai, 'target_issues': bi, 'differences': differences,
            'source_unsupported_commands': sum(_has_unsupported(x['commands']) for x, _ in a),
            'target_unsupported_commands': sum(_has_unsupported(x['commands']) for x, _ in b),
            'note': 'SetAutopilot TM port values normalized; empty calls are counted but not compared'}


def _calls(records, cutoff):
    groups = defaultdict(lambda: {'begin': [], 'blueprint': [], 'end': []})
    unlinked = []
    for row in records:
        kind = row.get('kind')
        if kind in ('spawn_recipe_begin', 'spawn_recipe_end'):
            groups[row.get('call_id')]['begin' if kind.endswith('begin') else 'end'].append(row)
        elif kind == 'spawn_blueprint_resolved':
            if row.get('call_id') is None:
                if type(row.get('frame')) is int and row['frame'] <= cutoff:
                    unlinked.append(row)
            else:
                groups[row['call_id']]['blueprint'].append(row)
    selected, issues = [], []
    for call_id, group in groups.items():
        begins = group['begin']
        if len(begins) != 1 or type(begins[0].get('frame')) is not int:
            issues.append({'call_id': call_id, 'reason': 'missing or ambiguous start'})
            continue
        begin = begins[0]
        if begin['frame'] > cutoff:
            continue
        if len(group['blueprint']) != 1 or len(group['end']) != 1:
            issues.append({'call_id': call_id, 'reason': 'missing or ambiguous blueprint or result'})
            continue
        blueprint, end = group['blueprint'][0], group['end'][0]
        if any(type(r.get('frame')) is not int or r['frame'] > cutoff for r in (blueprint, end)):
            issues.append({'call_id': call_id, 'reason': 'spawn spans or lacks cutoff frame'})
            continue
        selected.append((begin, blueprint, end))
    selected.sort(key=lambda triple: triple[0]['sequence'])
    return selected, unlinked, issues


def compare_spawn_prefix(source_records, target_records, source_first, target_first, source_last, target_last):
    if any(type(v) is not int for v in (source_first, target_first, source_last, target_last)):
        raise ValueError('invalid prefix bounds')
    if source_last < source_first or target_last-target_first != source_last-source_first:
        raise ValueError('inconsistent prefix lengths')
    a, unlinked_a, issues_a = _calls(source_records, source_last)
    b, unlinked_b, issues_b = _calls(target_records, target_last)
    differences = []
    if len(a) != len(b):
        differences.append({'field': 'call_count', 'source': len(a), 'target': len(b)})
    for i, (left, right) in enumerate(zip(a, b)):
        for n, (x, y) in enumerate(zip(left, right)):
            keys = ('request',) if n == 0 else (('blueprint',) if n == 1 else ('actor', 'error'))
            if x['frame']-source_first != y['frame']-target_first:
                differences.append({'call_index': i, 'field': ('begin', 'blueprint', 'end')[n] + '.frame_offset',
                                    'source': x['frame']-source_first, 'target': y['frame']-target_first})
            for key in keys:
                if x.get(key) != y.get(key):
                    differences.append({'call_index': i, 'field': key, 'source': x.get(key), 'target': y.get(key)})
    def coverage(records, calls, first, last):
        frames = [r for r in records if r.get('kind') == 'frame' and r.get('frame') == first]
        if len(frames) != 1:
            raise ValueError('first world observation missing or ambiguous')
        initial = [(x, first, frames[0].get('sequence')) for x in frames[0]['actors']
                   if x['type'].startswith(('vehicle.', 'walker.pedestrian.'))]
        later = [(r['actor'], r['frame'], r.get('sequence')) for r in records if r.get('kind') == 'actor_first_observed' and
                 type(r.get('frame')) is int and first < r['frame'] <= last and
                 r['actor']['type'].startswith(('vehicle.', 'walker.pedestrian.'))]
        spawned = [end for _, _, end in calls if isinstance(end.get('actor'), dict)]
        uncovered = []
        for actor, frame, sequence in initial + later:
            if type(sequence) is not int:
                raise ValueError('actor observation sequence missing')
            if not any((end['actor']['id'], end['actor']['type']) == (actor['id'], actor['type']) and
                       type(end.get('sequence')) is int and end['sequence'] < sequence and end['frame'] <= frame
                       for end in spawned):
                uncovered.append({'id': actor['id'], 'type': actor['type'], 'observation_frame': frame})
        return {'initial_dynamic_actors': len(initial), 'later_dynamic_appearances': len(later),
                'observed_actor_ids_not_in_prior_single_spawn_results': uncovered,
                'scope': 'observed dynamic actors only; same-episode ID association'}
    return {'scope': 'provider single-spawn observations through recorded-control prefix', 'training_ready': False,
            'source_single_calls': len(a), 'target_single_calls': len(b),
            'source_batch_or_unlinked_blueprints': len(unlinked_a), 'target_batch_or_unlinked_blueprints': len(unlinked_b),
            'source_issues': issues_a, 'target_issues': issues_b, 'differences': differences,
            'source_observed_dynamic_actor_coverage': coverage(source_records, a, source_first, source_last),
            'target_observed_dynamic_actor_coverage': coverage(target_records, b, target_first, target_last),
            'limitations': ['single-provider spawn observations are not a complete lifecycle journal',
                'batch, direct actor mutations, sensor spawns and hidden simulator state may not be captured',
                'initial map props are not accounted for by dynamic actor coverage',
                'same-ID/type matches do not establish cross-episode identity',
                'observations can race scenario worker and do not prove frame-atomic RPC application',
                'this comparison does not validate reconstruction or training acceptance']}
