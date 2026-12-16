#!/usr/bin/env python3
"""Compare dynamic actors in a partial PDM reconstruction and benchmark PDM replay."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.paired_actor_motion import compare_motion, state_errors
from feedback_pipeline.recorded_scene_compare import compare_sample


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ('probe', 'replay-trace', 'benchmark-pdm-trace', 'output'):
        parser.add_argument('--' + arg, type=Path, required=True)
    parser.add_argument('--include-terminal', action='store_true',
                        help='also compare the state following the last partial PDM control')
    args = parser.parse_args()
    probe = json.loads(args.probe.read_text())
    replay, _, replay_settings = read_trace(args.replay_trace)
    benchmark, benchmark_frames, benchmark_settings = read_trace(args.benchmark_pdm_trace)
    if (probe.get('status') != 'completed' or probe.get('training_ready') is not False or
            probe.get('source_trace_sha256') != sha(args.replay_trace) or
            not replay_settings.get('control_replay_source_sha256') or
            replay_settings['control_replay_source_sha256'] != benchmark_settings.get('control_replay_source_sha256')):
        raise ValueError('incompatible replay provenance')
    mapping_frames = {r['frame']: r['source_frame'] for r in replay if r['kind'] == 'replayed_control'}
    controls = {r['source_frame']: r for r in benchmark if r['kind'] == 'diagnostic_pdm_control'}
    world = {r['frame']: r for r in benchmark_frames}
    observations = {r['frame']: r for r in probe['event_actor_observations']}
    if len(observations) != len(probe['event_actor_observations']):
        raise ValueError('duplicate partial actor observation frame')
    decisions = probe['pdm_decisions']
    if not decisions or any(b['source_frame'] != a['source_frame']+1 or b['target_frame'] != a['target_frame']+1
                            for a, b in zip(decisions, decisions[1:])):
        raise ValueError('PDM decisions absent or not consecutive')
    first = decisions[0]['source_frame']
    if first != probe['camera_capture']['source_replay_frame']:
        raise ValueError('handoff mismatch')
    candidate = next(r for r in probe['background_follow_frames'] if r['source_observed_frame'] == first)
    mapping = {r['source_id']: r['target_id'] for r in candidate['actors']}
    mapping[probe['source_actor']['id']] = probe['ego_spawn']['target_actor_id']
    rows, control_differences = [], []
    for decision in decisions:
        source_frame = mapping_frames.get(decision['source_frame'])
        marker = controls.get(source_frame)
        if marker is None:
            raise ValueError('missing mapped PDM control')
        if marker['control'] != decision['control']:
            control_differences.append({'source_frame': source_frame, 'benchmark': marker['control'],
                                        'partial': decision['control']})
        left_inputs = marker['policy_diagnostic']['vehicle_inputs']
        right_inputs = decision['policy_diagnostic']['vehicle_inputs']
        left = {x['id']: x['type'] for x in left_inputs}
        right = {x['id']: x['type'] for x in right_inputs}
        if len(left) != len(left_inputs) or len(right) != len(right_inputs):
            raise ValueError('duplicate PDM vehicle input')
        ego_left, ego_right = probe['source_actor']['id'], probe['ego_spawn']['target_actor_id']
        left.pop(ego_left, None)
        right.pop(ego_right, None)
        if any(i in left and j in right and left[i] != right[j] for i, j in mapping.items()):
            raise ValueError('mapped vehicle type changed')
        partial = observations.get(decision['target_frame'])
        if partial is None:
            raise ValueError('missing partial actor observation for PDM decision')
        full = world[marker['frame']]
        if (full['end_frame'] != full['frame'] or full['failures'] or
                partial['end_frame'] != partial['frame'] or partial['failures']):
            raise ValueError('invalid actor observation')
        # Preserve established identities and only associate new actors when
        # proximity, type and role make the pairing mutually unambiguous.
        compare_sample(full['actors'], partial['actors'], mapping)
        result = compare_motion(full, partial, mapping)
        a = [a for a in full['actors'] if a['id'] == full['ego_id']]
        b = [a for a in partial['actors'] if a['id'] == partial['ego_id']]
        if len(a) != 1 or len(b) != 1 or a[0]['type'] != b[0]['type']:
            raise ValueError('ego observation missing or incompatible')
        rows.append({'source_frame': source_frame, 'target_frame': decision['target_frame'],
                     'ego_errors': state_errors(a[0], b[0]), **result})
    if not rows:
        raise ValueError('no matched observation frames')
    metrics = ('position_m', 'rotation_deg', 'velocity_mps', 'angular_velocity_degps', 'acceleration_mps2')
    comparisons = [actor for row in rows for actor in row['matched']]
    if not comparisons:
        raise ValueError('no matched actors')
    terminal = None
    if args.include_terminal:
        last = decisions[-1]
        source_frame = last['source_frame'] + 1
        target_frame = last['target_frame'] + 1
        marker = controls.get(mapping_frames.get(source_frame))
        partial = observations.get(target_frame)
        full = world.get(marker['frame']) if marker else None
        if (partial is None or full is None or full['frame'] != full['end_frame'] or full['failures'] or
                partial['frame'] != partial['end_frame'] or partial['failures']):
            raise ValueError('terminal actor observation missing or invalid')
        compare_sample(full['actors'], partial['actors'], mapping)
        result = compare_motion(full, partial, mapping)
        left_ego = [a for a in full['actors'] if a['id'] == full['ego_id']]
        right_ego = [a for a in partial['actors'] if a['id'] == partial['ego_id']]
        if len(left_ego) != 1 or len(right_ego) != 1 or left_ego[0]['type'] != right_ego[0]['type']:
            raise ValueError('terminal ego observation missing or incompatible')
        terminal = {'source_frame': mapping_frames[source_frame], 'target_frame': target_frame,
                    'ego_errors': state_errors(left_ego[0], right_ego[0]), **result}
    report = {'scope': 'dynamic actors during mapped PDM decisions; diagnostic only', 'training_ready': False,
              'probe_sha256': sha(args.probe), 'replay_trace_sha256': sha(args.replay_trace),
              'benchmark_pdm_trace_sha256': sha(args.benchmark_pdm_trace), 'actor_mapping': mapping,
              'paired_frames': len(rows), 'matched_actor_observations': len(comparisons),
              'max_errors': {key: max(row[key] for row in comparisons) for key in metrics},
              'max_ego_errors': {key: max(row['ego_errors'][key] for row in rows) for key in metrics},
              'control_differences': control_differences, 'frames': rows, 'terminal_observation': terminal,
              'limitations': ['different controls or ego states can legitimately lead to different actor behavior',
                              'actor mapping is observational; unique proximity/type/role matches are not proven identities',
                              'actor reads are non-atomic and omit hidden simulator and scenario state',
                              'static actors and pedestrians not captured by the input mapping can remain unmatched',
                              'matching this scene does not establish a general reconstruction acceptance threshold']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({key: report[key] for key in ('paired_frames', 'matched_actor_observations', 'max_errors', 'max_ego_errors')}))
    print(json.dumps({'control_differences': len(control_differences)}))
    print(json.dumps({'frames_with_unmatched': sum(bool(r['unmatched_source'] or r['unmatched_target']) for r in rows)}))
    if terminal:
        print(json.dumps({'terminal_matched': len(terminal['matched']),
                          'terminal_unmatched': [len(terminal['unmatched_source']), len(terminal['unmatched_target'])],
                          'terminal_max_errors': {key: max((row[key] for row in terminal['matched']), default=None)
                                                  for key in metrics},
                          'terminal_ego_errors': terminal['ego_errors']}))


if __name__ == '__main__':
    main()
