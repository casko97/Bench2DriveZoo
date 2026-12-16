#!/usr/bin/env python3
"""Compare sampled T-junction subtree and blocked test with the benchmark replay."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_scenario_inventory_compare import compare_scenario_inventories, _differences
from feedback_pipeline.benchmark_trace_compare import read_trace


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ('probe', 'replay-trace', 'benchmark-pdm-trace', 'output'):
        p.add_argument('--' + arg, required=True, type=Path)
    args = p.parse_args()
    probe = json.loads(args.probe.read_text())
    replay, _, rs = read_trace(args.replay_trace)
    benchmark, _, bs = read_trace(args.benchmark_pdm_trace)
    if (probe.get('status') != 'completed' or not probe.get('restored_t_junction') or
            probe.get('source_trace_sha256') != hashlib.sha256(args.replay_trace.read_bytes()).hexdigest() or
            not rs.get('control_replay_source_sha256') or rs['control_replay_source_sha256'] != bs.get('control_replay_source_sha256')):
        raise ValueError('incompatible probe or benchmark provenance')
    mapping = {r['frame']: r['source_frame'] for r in replay if r['kind'] == 'replayed_control'}
    trees = {r['source_frame']: r for r in benchmark if r['kind'] == 'replay_scenario_series'}
    source_ego, target_ego = probe['source_actor']['id'], probe['ego_spawn']['target_actor_id']

    def remap_actor(value):
        if isinstance(value, dict):
            return {k: (target_ego if k == 'actor_id' and v == source_ego else remap_actor(v)) for k, v in value.items()}
        if isinstance(value, list):
            return [remap_actor(v) for v in value]
        return value

    def subtree(inventory, path):
        result = copy.deepcopy(inventory)
        result['nodes'] = []
        for node in inventory['nodes']:
            if node['path'][:len(path)] == path:
                node = remap_actor(copy.deepcopy(node))
                node['path'] = node['path'][len(path):]
                result['nodes'].append(node)
        if not result['nodes']:
            raise ValueError('benchmark subtree missing')
        result['blocked_timeout_observation'] = {'status': 'unsupported'}
        return result

    samples = []
    for sample in probe.get('live_t_junction_observations', []):
        frame = sample['source_frame']
        if frame not in mapping or mapping[frame] not in trees:
            raise ValueError('unmapped scenario sample')
        source = trees[mapping[frame]]['inventory']
        comparisons = {}
        for label, path in (('behavior', [2, 0, 2]), ('criteria', [3, 8])):
            target = copy.deepcopy(sample[label])
            target['matches_candidate_frame'] = (target.get('start_frame') == sample['target_frame'] == target.get('end_frame'))
            comparisons[label] = compare_scenario_inventories(subtree(source, path), target)
        blocked = [n for n in source['nodes'] if n['name'] == 'AgentBlockedTest']
        if len(blocked) != 1 or blocked[0]['state_observation']['status'] != 'partial':
            raise ValueError('benchmark blocked-test observation missing')
        differences = []
        _differences(remap_actor(blocked[0]['state_observation']['state']), sample['blocked'], 'blocked', differences, 1e-6)
        samples.append({'replay_source_frame': frame, 'benchmark_source_frame': mapping[frame],
                        'behavior': comparisons['behavior'], 'criteria': comparisons['criteria'],
                        'blocked_differences': differences})
    expected = [r['source_frame'] for r in probe.get('live_triggerer_observations', [])]
    if not samples or [r['replay_source_frame'] for r in samples] != expected:
        raise ValueError('scenario samples incomplete')
    report = {'scope': 'sampled T-junction subtree and blocked-test peer; diagnostic only',
              'samples': samples, 'training_ready': False,
              'limitations': ['tree and other criteria are incomplete', 'observations are partial and not atomic',
                              'matching sampled states does not prove complete scenario or simulator restoration']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'samples': len(samples), 'differences_per_sample': [
        len(r['behavior']['differences']) + len(r['criteria']['differences']) + len(r['blocked_differences']) for r in samples]}))


if __name__ == '__main__':
    main()
