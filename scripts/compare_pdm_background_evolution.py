#!/usr/bin/env python3
"""Compare sampled non-ego actor motion after a diagnostic PDM handoff."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ('source-trace', 'target-trace', 'output'):
        p.add_argument('--' + arg, required=True, type=Path)
    args = p.parse_args()
    digest = hashlib.sha256(args.source_trace.read_bytes()).hexdigest()
    _, source_frames, _ = read_trace(args.source_trace)
    target, target_frames, settings = read_trace(args.target_trace)
    if settings.get('control_replay_source_sha256') != digest:
        raise ValueError('source trace mismatch')
    controls = [r for r in target if r['kind'] == 'diagnostic_pdm_control']
    if not controls or any(b['source_frame'] != a['source_frame'] + 1 or b['frame'] != a['frame'] + 1
                           for a, b in zip(controls, controls[1:])):
        raise ValueError('missing or nonconsecutive PDM controls')
    source = {r['frame']: r for r in source_frames}
    replay = {r['frame']: r for r in target_frames}
    frame_mapping = {r['frame']: r['source_frame'] for r in controls}
    rpc_begins = {r['call_id']: r for r in target if r['kind'] == 'background_rpc_begin'}
    rpc_ends = {r['call_id']: r for r in target if r['kind'] == 'background_rpc_end'}
    completions = [r for r in target if r['kind'] == 'replay_control_complete']
    if len(completions) != 1:
        raise ValueError('replay completion missing or ambiguous')
    if (len(rpc_begins) != sum(r['kind'] == 'background_rpc_begin' for r in target) or
            len(rpc_ends) != sum(r['kind'] == 'background_rpc_end' for r in target) or
            set(rpc_begins) != set(rpc_ends)):
        raise ValueError('background RPCs missing or duplicated')
    removals = []
    for call_id, begin in rpc_begins.items():
        end = rpc_ends[call_id]
        if begin['actor']['id'] != end['actor']['id']:
            raise ValueError('background RPC actor differs')
        if begin['frame'] in frame_mapping:
            removals.append({'source_frame': frame_mapping[begin['frame']], 'target_frame': begin['frame'],
                'id': begin['actor']['id'], 'type': begin['actor']['type'], 'caller': begin.get('caller'),
                'trace_sequence': begin['sequence'],
                'after_replay_complete': begin['sequence'] > completions[0]['sequence'],
                'destroy': end['destroy'], 'method_error': end['method_error'],
                'swallowed_runtime_error': end['swallowed_runtime_error']})
    actors = {}
    missing, mismatches = [], []
    for marker in controls:
        a, b = source[marker['source_frame']], replay[marker['frame']]
        if a['end_frame'] != a['frame'] or b['end_frame'] != b['frame'] or a['failures'] or b['failures']:
            raise ValueError('invalid world observations')
        def dynamic(row):
            selected = [x for x in row['actors'] if x['id'] != row['ego_id'] and
                        x['type'].startswith(('vehicle.', 'walker.pedestrian.'))]
            result = {x['id']: x for x in selected}
            if len(result) != len(selected):
                raise ValueError('duplicate actor ID')
            return result
        left, right = dynamic(a), dynamic(b)
        if set(left) != set(right):
            missing.append({'source_frame': a['frame'], 'only_source': sorted(set(left)-set(right)),
                            'only_target': sorted(set(right)-set(left))})
        for actor_id in left.keys() & right.keys():
            x, y = left[actor_id], right[actor_id]
            if (x['type'], x['role']) != (y['type'], y['role']):
                mismatches.append({'source_frame': a['frame'], 'id': actor_id})
                continue
            pos = math.dist(x['transform']['location'], y['transform']['location'])
            velocity = math.dist(x['velocity'], y['velocity'])
            item = actors.setdefault(actor_id, {'id': actor_id, 'type': x['type'], 'role': x['role'],
                'frames': 0, 'max_position_difference_m': 0., 'max_velocity_difference_mps': 0.,
                'first_position_difference_over_10cm_source_frame': None})
            item['frames'] += 1
            item['max_position_difference_m'] = max(item['max_position_difference_m'], pos)
            item['max_velocity_difference_mps'] = max(item['max_velocity_difference_mps'], velocity)
            if pos > .1 and item['first_position_difference_over_10cm_source_frame'] is None:
                item['first_position_difference_over_10cm_source_frame'] = a['frame']
    report = {'scope': 'sampled non-ego dynamic actor motion after PDM takeover; diagnostic only',
              'training_ready': False, 'source_trace_sha256': digest, 'frames': len(controls),
              'source_frame_range': [controls[0]['source_frame'], controls[-1]['source_frame']],
              'actor_rows': sorted(actors.values(), key=lambda x: x['id']),
              'frames_with_different_actor_id_sets': missing, 'type_or_role_mismatches': mismatches,
              'target_background_removals': removals,
              'limitations': ['source and target use different ego controls after handoff',
                  'same-ID/type/role pairing does not prove actor identity', 'actor observations are not atomic',
                  'background RPC callsites are present only in traces captured with callsite instrumentation',
                  'the final mapped frame can include shutdown operations after replay completion',
                  'position differences do not establish causal response to ego',
                  'final applied control effect is not observed', 'no scenario or safety acceptance']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'frames': len(controls), 'actors': len(actors),
                      'frames_with_different_actor_id_sets': len(missing),
                      'type_or_role_mismatches': len(mismatches)}))


if __name__ == '__main__':
    main()
