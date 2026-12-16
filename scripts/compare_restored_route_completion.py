#!/usr/bin/env python3
"""Compare sampled restored route or in-route state against a benchmark PDM run."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_scenario_inventory_compare import _differences
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.route_completion_restore import select_replay_criterion


def compare_initial_criterion(init_records, init_frames, init_settings, target_records, target_frames,
                              target_settings, *, source_sha256, source_frame, reference_frame,
                              criterion, restored_source_actor_id):
    """Check observed criterion state when initialization and comparison use distinct replays."""
    options = dict(source_sha256=source_sha256, source_frame=source_frame,
                   reference_frame=reference_frame, criterion=criterion)
    initial = dict(select_replay_criterion(init_records, init_frames, init_settings, **options))
    target = dict(select_replay_criterion(target_records, target_frames, target_settings, **options))
    if initial.pop('actor_id') != restored_source_actor_id:
        raise ValueError('initial criterion actor differs from restored actor')
    target.pop('actor_id')
    differences = []
    _differences(initial, target, 'initial_criterion', differences, 1e-6)
    if differences:
        raise ValueError('initial criterion observations differ: {}'.format(differences))
    return {'compared_fields_match': True, 'differences': differences,
            'scope': 'partial criterion observations at mapped candidate; hidden state not checked'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ('probe', 'replay-trace', 'benchmark-pdm-trace', 'output'):
        parser.add_argument('--' + arg, required=True, type=Path)
    parser.add_argument('--criterion', choices=('route_completion', 'in_route'), default='route_completion')
    parser.add_argument('--initialization-trace', type=Path,
                        help='trace used to initialize the partial criterion, if different from benchmark')
    args = parser.parse_args()
    probe = json.loads(args.probe.read_text())
    replay, replay_frames, source_settings = read_trace(args.replay_trace)
    benchmark, frames, target_settings = read_trace(args.benchmark_pdm_trace)
    restored = probe.get('restored_' + args.criterion)
    node_name = 'RouteCompletionTest' if args.criterion == 'route_completion' else 'InRouteTest'
    benchmark_digest = hashlib.sha256(args.benchmark_pdm_trace.read_bytes()).hexdigest()
    init_path = args.initialization_trace or args.benchmark_pdm_trace
    init_digest = hashlib.sha256(init_path.read_bytes()).hexdigest()
    if (probe.get('status') != 'completed' or not isinstance(restored, dict) or
            restored.get('training_ready') is not False or restored.get('source_trace_sha256') != init_digest or
            probe.get('source_trace_sha256') != hashlib.sha256(args.replay_trace.read_bytes()).hexdigest() or
            not source_settings.get('control_replay_source_sha256') or
            source_settings['control_replay_source_sha256'] != target_settings.get('control_replay_source_sha256')):
        raise ValueError('incompatible criterion probe or benchmark provenance')
    mapping = {r['frame']: r['source_frame'] for r in replay if r['kind'] == 'replayed_control'}
    bridge = None
    if init_digest != benchmark_digest:
        initial_records, initial_frames, initial_settings = read_trace(init_path)
        candidate = probe.get('camera_capture', {}).get('source_replay_frame')
        reference = [row for row in replay_frames if row['frame'] == candidate]
        if candidate not in mapping or len(reference) != 1:
            raise ValueError('mapped candidate reference is missing or ambiguous')
        bridge = compare_initial_criterion(initial_records, initial_frames, initial_settings,
            benchmark, frames, target_settings, source_sha256=source_settings['control_replay_source_sha256'],
            source_frame=mapping[candidate], reference_frame=reference[0], criterion=node_name,
            restored_source_actor_id=restored['source_actor_id'])
    trees = {r['source_frame']: r for r in benchmark if r['kind'] == 'replay_scenario_series'}
    worlds = {r['frame']: r for r in frames}
    samples, seen = [], set()
    for sample in probe.get('live_' + args.criterion + '_observations', []):
        frame = sample['source_frame']
        if frame in seen or frame not in mapping or mapping[frame] not in trees:
            raise ValueError('duplicate or unmapped criterion sample')
        seen.add(frame)
        tree, observed = trees[mapping[frame]], sample.get('state_observation', {})
        inventory = tree['inventory']
        if (inventory.get('truncated') or inventory.get('errors') or not inventory.get('same_frame') or
                not inventory.get('matches_candidate_frame')):
            raise ValueError('invalid benchmark tree observation')
        nodes = [n for n in inventory['nodes'] if n['type'] ==
                 'srunner.scenariomanager.scenarioatomics.atomic_criteria.' + node_name]
        if (len(nodes) != 1 or nodes[0].get('state_observation', {}).get('status') != 'partial' or
                observed.get('status') != 'partial' or tree['frame'] not in worlds):
            raise ValueError('criterion observation missing')
        expected, actual = dict(nodes[0]['state_observation']['state']), dict(observed['state'])
        if (expected.get('actor_id') != worlds[tree['frame']]['ego_id'] or
                actual.get('actor_id') != restored['target_actor_id']):
            raise ValueError('criterion ego mapping differs')
        expected.pop('actor_id')
        actual.pop('actor_id')
        differences = []
        if nodes[0]['status'] != sample['status']:
            differences.append({'field': 'status', 'source': nodes[0]['status'], 'target': sample['status']})
        _differences(expected, actual, args.criterion, differences, 1e-6)
        samples.append({'replay_source_frame': frame, 'benchmark_source_frame': mapping[frame],
                        'differences': differences})
    expected_frames = [r['source_frame'] for r in probe.get('live_background_observations', [])]
    if not samples or [r['replay_source_frame'] for r in samples] != expected_frames:
        raise ValueError('criterion observation series incomplete')
    report = {'scope': 'sampled {} after PDM takeover; diagnostic only'.format(args.criterion), 'training_ready': False,
              'initialization_trace_sha256': init_digest, 'benchmark_trace_sha256': benchmark_digest,
              'initialization_bridge': bridge, 'samples': samples, 'limitations': ['state was captured from the full replay, not the original event',
                  'observations are partial and not atomic', 'other criterion and scenario states remain unvalidated']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'samples': len(samples), 'differences_per_sample': [len(r['differences']) for r in samples]}))


if __name__ == '__main__':
    main()
