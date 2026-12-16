#!/usr/bin/env python3
"""Compare a restored triggerer against sampled full-benchmark PDM replay state."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_scenario_inventory_compare import _differences
from feedback_pipeline.benchmark_trace_compare import read_trace


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ('probe', 'replay-trace', 'benchmark-pdm-trace', 'output'):
        p.add_argument('--' + arg, type=Path, required=True)
    args = p.parse_args()
    probe = json.loads(args.probe.read_text())
    replay, _, rs = read_trace(args.replay_trace)
    benchmark, _, bs = read_trace(args.benchmark_pdm_trace)
    if (probe.get('status') != 'completed' or not probe.get('restored_triggerer') or
            probe.get('source_trace_sha256') != hashlib.sha256(args.replay_trace.read_bytes()).hexdigest() or
            not rs.get('control_replay_source_sha256') or rs['control_replay_source_sha256'] != bs.get('control_replay_source_sha256')):
        raise ValueError('incompatible probe or benchmark provenance')
    mapping = {r['frame']: r['source_frame'] for r in replay if r['kind'] == 'replayed_control'}
    trees = {r['source_frame']: r for r in benchmark if r['kind'] == 'replay_scenario_series'}
    samples, seen = [], set()
    for sample in probe.get('live_triggerer_observations', []):
        frame = sample['source_frame']
        if frame in seen or frame not in mapping or mapping[frame] not in trees:
            raise ValueError('duplicate or unmapped triggerer sample')
        seen.add(frame)
        tree = trees[mapping[frame]]
        inventory = tree['inventory']
        if (inventory.get('truncated') or inventory.get('errors') or not inventory.get('same_frame') or
                not inventory.get('matches_candidate_frame')):
            raise ValueError('invalid benchmark tree observation')
        nodes = [n for n in inventory['nodes'] if n['type'] ==
                 'srunner.scenariomanager.scenarioatomics.atomic_behaviors.ScenarioTriggerer']
        if len(nodes) != 1 or nodes[0]['state_observation']['status'] != 'observed':
            raise ValueError('benchmark triggerer observation missing')
        differences = []
        _differences(nodes[0]['state_observation']['state'], sample['state'], 'triggerer', differences, 1e-6)
        samples.append({'replay_source_frame': frame, 'benchmark_source_frame': mapping[frame],
                        'differences': differences, 'state': sample['state']})
    expected = [r['source_frame'] for r in probe.get('live_background_observations', [])]
    if not samples or [r['replay_source_frame'] for r in samples] != expected:
        raise ValueError('triggerer series is incomplete')
    report = {'scope': 'sampled triggerer state after PDM takeover; diagnostic only',
              'samples': samples, 'training_ready': False,
              'limitations': ['other scenario nodes and blackboard values remain absent',
                              'observations are partial and not atomic',
                              'matching samples do not prove complete scenario restoration']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'samples': len(samples), 'differences_per_sample': [len(r['differences']) for r in samples]}))


if __name__ == '__main__':
    main()
