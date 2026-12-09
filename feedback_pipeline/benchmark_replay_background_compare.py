"""Compare observed background behavior requests across a recorded-control replay."""
from collections import defaultdict


def _pairs(records, kind):
    groups = defaultdict(lambda: {'begin': [], 'end': []})
    for row in records:
        if row.get('kind') in (kind + '_begin', kind + '_end'):
            groups[row.get('call_id')]['begin' if row['kind'].endswith('_begin') else 'end'].append(row)
    frames = defaultdict(list)
    for call_id, group in groups.items():
        if type(call_id) is not int or len(group['begin']) != 1 or len(group['end']) != 1:
            raise ValueError('unpaired or ambiguous {} call'.format(kind))
        begin, end = group['begin'][0], group['end'][0]
        if type(begin.get('frame')) is not int or type(end.get('frame')) is not int:
            raise ValueError('background call lacks observed frame')
        if kind == 'background_speed':
            value = {'state': begin.get('state'), 'source_sha256': begin.get('source_sha256'),
                     'method_error': end.get('method_error'), 'frame_span': end['frame']-begin['frame']}
        else:
            value = {'method': begin.get('method'), 'args': begin.get('args'), 'kwargs': begin.get('kwargs'),
                     'result': end.get('result'), 'method_error': end.get('method_error'),
                     'frame_span': end['frame']-begin['frame']}
        frames[begin['frame']].append((begin['sequence'], value))
    return {frame: [value for _, value in sorted(values)] for frame, values in frames.items()}


def compare_replay_background(source_records, target_records, replay_audit):
    if not replay_audit.get('control_stream_complete') or replay_audit.get('control_errors'):
        raise ValueError('recorded control replay did not pass its stream audit')
    actors = replay_audit.get('same_id_actor_observations', {})
    if (actors.get('frames_with_different_id_sets') != 0 or actors.get('id_type_role_mismatches') != 0 or
            actors.get('read_failures') != 0 or not actors.get('pairs')):
        raise ValueError('same-ID actor observation is incomplete or inconsistent')
    markers = [row for row in target_records if row.get('kind') == 'replayed_control']
    if len(markers) != replay_audit.get('planned_controls'):
        raise ValueError('replay marker count differs from audit')
    report = {'scope': 'observed background speed and TM call streams, not complete scenario state',
              'frames': len(markers), 'same_id_assumption': True, 'streams': {},
              'scenario_state_validated': False,
              'limitations': ['actor IDs are episode-local and matching IDs/type/role do not prove identity',
                  'calls and frame reads are not atomic and other mutation paths are not covered']}
    for kind in ('background_speed', 'background_tm'):
        source, target = _pairs(source_records, kind), _pairs(target_records, kind)
        mismatches = []
        source_calls = target_calls = 0
        for offset, marker in enumerate(markers):
            left, right = source.get(marker['source_frame'], []), target.get(marker['frame'], [])
            source_calls += len(left)
            target_calls += len(right)
            if left != right:
                mismatches.append({'offset': offset, 'source_frame': marker['source_frame'],
                                   'target_frame': marker['frame'], 'source': left, 'target': right})
        report['streams'][kind] = {'source_calls': source_calls, 'target_calls': target_calls,
                                   'differing_frames': len(mismatches), 'first_difference': mismatches[0] if mismatches else None}
    return report
