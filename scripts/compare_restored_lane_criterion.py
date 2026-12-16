#!/usr/bin/env python3
"""Compare a partially restored lane criterion with sampled benchmark state."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_scenario_inventory_compare import _differences
from feedback_pipeline.benchmark_trace_compare import read_trace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ('probe', 'replay-trace', 'benchmark-pdm-trace', 'output'):
        parser.add_argument('--' + arg, required=True, type=Path)
    args = parser.parse_args()
    probe = json.loads(args.probe.read_text())
    replay, _, source_settings = read_trace(args.replay_trace)
    benchmark, frames, target_settings = read_trace(args.benchmark_pdm_trace)
    lane = probe.get('restored_lane')
    if (probe.get('status') != 'completed' or not isinstance(lane, dict) or lane.get('training_ready') is not False or
            probe.get('source_trace_sha256') != hashlib.sha256(args.replay_trace.read_bytes()).hexdigest() or
            not source_settings.get('control_replay_source_sha256') or
            source_settings['control_replay_source_sha256'] != target_settings.get('control_replay_source_sha256')):
        raise ValueError('incompatible lane probe or benchmark provenance')
    mapping = {r['frame']: r['source_frame'] for r in replay if r['kind'] == 'replayed_control'}
    trees = {r['source_frame']: r for r in benchmark if r['kind'] == 'replay_scenario_series'}
    worlds = {r['frame']: r for r in frames}
    samples, seen = [], set()
    for sample in probe.get('live_lane_observations', []):
        frame = sample['source_frame']
        if frame in seen or frame not in mapping or mapping[frame] not in trees:
            raise ValueError('duplicate or unmapped lane sample')
        seen.add(frame)
        tree = trees[mapping[frame]]
        inventory = tree['inventory']
        if (inventory.get('truncated') or inventory.get('errors') or not inventory.get('same_frame') or
                not inventory.get('matches_candidate_frame')):
            raise ValueError('invalid benchmark tree observation')
        nodes = [n for n in inventory['nodes'] if n['type'] ==
                 'srunner.scenariomanager.scenarioatomics.atomic_criteria.OutsideRouteLanesTest']
        observed = sample.get('state_observation', {})
        if (len(nodes) != 1 or nodes[0].get('state_observation', {}).get('status') != 'partial' or
                observed.get('status') != 'partial' or tree['frame'] not in worlds):
            raise ValueError('lane criterion observation missing')
        expected = dict(nodes[0]['state_observation']['state'])
        actual = dict(observed['state'])
        if expected.get('actor_id') != worlds[tree['frame']]['ego_id'] or actual.get('actor_id') != lane['target_actor_id']:
            raise ValueError('lane ego actor mapping differs')
        expected.pop('actor_id')
        actual.pop('actor_id')
        differences = []
        if nodes[0]['status'] != sample['status']:
            differences.append({'field': 'status', 'source': nodes[0]['status'], 'target': sample['status']})
        _differences(expected, actual, 'lane', differences, 1e-6)
        samples.append({'replay_source_frame': frame, 'benchmark_source_frame': mapping[frame],
                        'differences': differences})
    expected_frames = [r['source_frame'] for r in probe.get('live_background_observations', [])]
    if not samples or [r['replay_source_frame'] for r in samples] != expected_frames:
        raise ValueError('lane observation series incomplete')
    report = {'scope': 'sampled lane criterion fields after PDM takeover; diagnostic only',
              'samples': samples, 'training_ready': False,
              'limitations': ['lane state was captured from the full replay, not the original event',
                  'observations are partial and not atomic', 'other criterion and scenario states remain unvalidated']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'samples': len(samples), 'differences_per_sample': [len(r['differences']) for r in samples]}))


if __name__ == '__main__':
    main()
