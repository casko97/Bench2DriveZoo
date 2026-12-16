#!/usr/bin/env python3
"""Compare a source-derived partial PDM release with a full benchmark replay."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.pdm_handoff_comparison import compare_pdm_handoff


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--probe', type=Path, required=True)
    p.add_argument('--replay-trace', type=Path, required=True)
    p.add_argument('--benchmark-pdm-trace', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    probe = json.loads(args.probe.read_text())
    replay, replay_frames, rs = read_trace(args.replay_trace)
    target, target_frames, ts = read_trace(args.benchmark_pdm_trace)
    if (probe.get('status') != 'completed' or probe.get('training_ready') is not False or
            probe.get('source_trace_sha256') != hashlib.sha256(args.replay_trace.read_bytes()).hexdigest() or
            not rs.get('control_replay_source_sha256') or
            rs['control_replay_source_sha256'] != ts.get('control_replay_source_sha256')):
        raise ValueError('incompatible source or target replay provenance')
    mapping = {r['frame']: r['source_frame'] for r in replay if r['kind'] == 'replayed_control'}
    base = {r['frame']: r for r in replay_frames}
    world = {r['frame']: r for r in target_frames}
    controls = {r['source_frame']: r for r in target if r['kind'] == 'diagnostic_pdm_control'}
    decisions = probe.get('pdm_decisions', [])
    samples = {r['source_observed_frame']: r for r in probe['background_follow_frames']}
    if not decisions or any(b['source_frame'] != a['source_frame']+1 for a, b in zip(decisions, decisions[1:])):
        raise ValueError('PDM decisions absent or nonconsecutive')
    first = decisions[0]['source_frame']
    if first != probe['camera_capture']['source_replay_frame']:
        raise ValueError('release does not match mapped event candidate')
    first_control = controls.get(mapping.get(first))
    if first_control is None:
        raise ValueError('missing mapped first PDM control')
    handoff = compare_pdm_handoff(decisions[0], first_control)
    if any(r['operations'] for r in probe['background_follow_frames'] if r['source_control_frame'] >= first):
        raise ValueError('source operations were applied after release')
    control_differences, error_residuals, direct_errors = [], [], []
    for decision in decisions:
        frame = decision['source_frame']
        if frame not in mapping or mapping[frame] not in controls:
            raise ValueError('missing mapped PDM control')
        other = controls[mapping[frame]]
        if decision['control'] != other['control']:
            control_differences.append({'replay_source_frame': frame, 'benchmark_source_frame': mapping[frame],
                                        'partial': decision['control'], 'benchmark': other['control']})
        next_frame = frame + 1
        if next_frame not in samples or next_frame not in mapping or mapping[next_frame] not in controls:
            raise ValueError('missing paired post-control sample')
        x, y = base[next_frame], world[controls[mapping[next_frame]]['frame']]
        if any(row.get('end_frame') != row.get('frame') or row.get('failures') for row in (x, y)):
            raise ValueError('invalid sampled world frame')
        a = next(item for item in x['actors'] if item['id'] == x['ego_id'])
        b = next(item for item in y['actors'] if item['id'] == y['ego_id'])
        errors = {'position_m': math.dist(a['transform']['location'], b['transform']['location']),
                  'rotation_deg': max(abs((u-v+180) % 360-180) for u, v in zip(a['transform']['rotation'], b['transform']['rotation'])),
                  'velocity_mps': math.dist(a['velocity'], b['velocity']),
                  'angular_velocity_degps': math.dist(a['angular_velocity'], b['angular_velocity']),
                  'acceleration_mps2': math.dist(a['acceleration'], b['acceleration'])}
        partial_errors = samples[next_frame]['ego_errors']
        error_residuals.append({key: abs(value-partial_errors[key]) for key, value in errors.items()})
        direct = samples[next_frame].get('target_ego')
        if direct is not None:
            direct_errors.append({'position_m': math.dist(direct['location'], b['transform']['location']),
                'rotation_deg': max(abs((u-v+180) % 360-180) for u, v in zip(direct['rotation'], b['transform']['rotation'])),
                'velocity_mps': math.dist(direct['velocity'], b['velocity']),
                'angular_velocity_degps': math.dist(direct['angular_velocity'], b['angular_velocity']),
                'acceleration_mps2': math.dist(direct['acceleration'], b['acceleration'])})
    if direct_errors and len(direct_errors) != len(decisions):
        raise ValueError('partial target ego states are incomplete')
    result = {'scope': 'partial reconstruction versus full benchmark PDM replay; diagnostic only',
              'paired_controls': len(decisions), 'control_differences': control_differences,
              'pdm_handoff': handoff,
              'max_difference_in_source_relative_error': {key: max(r[key] for r in error_residuals) for key in error_residuals[0]},
              'max_direct_ego_errors': ({key: max(r[key] for r in direct_errors) for key in direct_errors[0]}
                                        if direct_errors else None),
              'training_ready': False,
              'limitations': ['source-relative error magnitudes do not establish equal poses or directions',
                  'partial reconstruction omits scenario tree and later source lifecycle operations',
                  'matching controls and sampled errors do not establish safety or generalize to other events']}
    with args.output.open('x') as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'paired_controls': len(decisions), 'control_differences': len(control_differences),
                      'max_difference_in_source_relative_error': result['max_difference_in_source_relative_error'],
                      'max_direct_ego_errors': result['max_direct_ego_errors']}))


if __name__ == '__main__':
    main()
