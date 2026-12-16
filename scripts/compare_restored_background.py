#!/usr/bin/env python3
"""Compare sampled restored and benchmark background behavior after PDM takeover."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.benchmark_scenario_inventory_compare import _differences


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--probe', type=Path, required=True)
    p.add_argument('--replay-trace', type=Path, required=True)
    p.add_argument('--benchmark-pdm-trace', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    probe = json.loads(args.probe.read_text())
    replay, _, rs = read_trace(args.replay_trace)
    benchmark, _, bs = read_trace(args.benchmark_pdm_trace)
    if (probe.get('status') != 'completed' or not probe.get('restored_background', {}).get('compared_fields_match') or
            probe.get('source_trace_sha256') != hashlib.sha256(args.replay_trace.read_bytes()).hexdigest() or
            not rs.get('control_replay_source_sha256') or rs['control_replay_source_sha256'] != bs.get('control_replay_source_sha256')):
        raise ValueError('incompatible probe or benchmark provenance')
    frames = {r['frame']: r['source_frame'] for r in replay if r['kind'] == 'replayed_control'}
    controls = {r['source_frame']: r for r in benchmark if r['kind'] == 'diagnostic_pdm_control'}
    trees = {r['source_frame']: r for r in benchmark if r['kind'] == 'replay_scenario_series'}
    decisions = probe['pdm_decisions']
    first = decisions[0]['source_frame']
    candidate = next(r for r in probe['background_follow_frames'] if r['source_observed_frame'] == first)
    mapping = {probe['source_actor']['id']: probe['ego_spawn']['target_actor_id']}
    mapping.update({r['source_id']: r['target_id'] for r in candidate['actors']})
    if len(set(mapping.values())) != len(mapping):
        raise ValueError('aliased initial actor mapping')
    for decision in decisions:
        if decision['source_frame'] not in frames or frames[decision['source_frame']] not in controls:
            raise ValueError('missing mapped control')
        source = controls[frames[decision['source_frame']]]['policy_diagnostic']['vehicle_inputs']
        target = decision['policy_diagnostic']['vehicle_inputs']
        a = {x['id']: x['type'] for x in source}
        b = {x['id']: x['type'] for x in target}
        if len(a) != len(source) or len(b) != len(target):
            raise ValueError('duplicate input vehicle')
        if any(i not in a or j not in b or a[i] != b[j] for i, j in mapping.items()):
            raise ValueError('mapped actor absent or changed type')
        left, right = set(a)-set(mapping), set(b)-set(mapping.values())
        for typ in set(a[i] for i in left) | set(b[i] for i in right):
            x, y = [i for i in left if a[i] == typ], [i for i in right if b[i] == typ]
            if len(x) != 1 or len(y) != 1:
                raise ValueError('new actor correspondence missing or ambiguous')
            mapping[x[0]] = y[0]
    list_keys = {'actors', 'all_actors', 'opposite_actors', 'stopped_actors', 'stopped_back_actors'}
    def remap(value, key=None):
        if key == 'actor_id':
            return mapping[value]
        if key in list_keys:
            return [mapping[i] for i in value]
        if isinstance(value, dict):
            return {k: remap(v, k) for k, v in value.items()}
        if isinstance(value, list):
            return [remap(v) for v in value]
        return value
    samples = []
    for observed in probe['live_background_observations']:
        frame = observed['source_frame']
        tree = trees.get(frames.get(frame))
        if tree is None:
            raise ValueError('missing benchmark background sample')
        nodes = [n for n in tree['inventory']['nodes'] if n['type'] ==
                 'srunner.scenarios.background_activity.BackgroundBehavior']
        if len(nodes) != 1 or nodes[0]['state_observation']['status'] != 'partial':
            raise ValueError('invalid benchmark background observation')
        differences = []
        _differences(remap(nodes[0]['state_observation']['state']), observed['state'], 'background', differences, .001)
        samples.append({'replay_source_frame': frame, 'benchmark_source_frame': frames[frame],
                        'differences': differences, 'differences_truncated': len(differences) >= 100})
    result = {'scope': 'sampled partial background behavior after PDM handoff; diagnostic only',
              'actor_mapping': mapping, 'samples': samples, 'training_ready': False,
              'limitations': ['new actors are paired by first observed frame and unique vehicle type, not proven identity',
                  'observations are partial and not atomic', 'other scenario nodes and hidden simulator state remain absent',
                  'equal sampled fields do not establish full scenario restoration']}
    with args.output.open('x') as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'samples': len(samples), 'mapped_actors': len(mapping),
                      'differences_per_sample': [len(r['differences']) for r in samples]}))


if __name__ == '__main__':
    main()
