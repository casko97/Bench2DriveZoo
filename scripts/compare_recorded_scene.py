#!/usr/bin/env python3
"""Compare sampled reconstructed traffic with the recorded-control replay."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.recorded_scene_compare import compare_sample


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ('probe', 'replay-trace', 'output'):
        p.add_argument('--' + arg, required=True, type=Path)
    options = p.add_mutually_exclusive_group()
    options.add_argument('--require-every-frame', action='store_true',
                   help='require an observation for every released control frame')
    options.add_argument('--common-history', action='store_true',
                         help='compare the recorded-control history through a PDM handoff at 20 Hz')
    args = p.parse_args()
    probe = json.loads(args.probe.read_text())
    _, frames, _ = read_trace(args.replay_trace)
    if (probe.get('status') != 'completed' or
            (not args.common_history and not probe.get('scenario_recorded_controls_scope')) or
            probe.get('source_trace_sha256') != hashlib.sha256(args.replay_trace.read_bytes()).hexdigest()):
        raise ValueError('incompatible recorded-control probe')
    worlds = {r['frame']: r for r in frames}
    mapping = {probe['source_actor']['id']: probe['ego_spawn']['target_actor_id']}
    samples, seen = [], set()
    candidate = probe['camera_capture']['source_replay_frame']
    rows = (probe.get('event_actor_observations', []) if args.common_history else
            probe.get('live_scene_actor_observations', []))
    for row in rows:
        frame = row['source_replay_frame'] if args.common_history else row['source_frame']
        if args.common_history and frame > candidate:
            continue
        if (frame in seen or frame not in worlds or row['frame'] != row['end_frame'] or row['failures'] or
                worlds[frame]['frame'] != worlds[frame]['end_frame'] or worlds[frame]['failures']):
            raise ValueError('invalid sampled scene observation')
        if (worlds[frame]['ego_id'] != probe['source_actor']['id'] or
                row['ego_id'] != probe['ego_spawn']['target_actor_id'] or
                sum(a['id'] == worlds[frame]['ego_id'] for a in worlds[frame]['actors']) != 1 or
                sum(a['id'] == row['ego_id'] for a in row['actors']) != 1):
            raise ValueError('source or target ego observation is missing or inconsistent')
        seen.add(frame)
        sample = compare_sample(worlds[frame]['actors'], row['actors'], mapping)
        if any(not all(key in pair for key in ('rotation_deg', 'angular_velocity_degps', 'acceleration_mps2'))
               for pair in sample['pairs']):
            raise ValueError('mapped actor is missing motion or orientation data')
        sample['replay_frame'] = frame
        sample['target_frame'] = row['frame']
        samples.append(sample)
    if args.common_history:
        expected = list(range(candidate - 21, candidate + 1))
    elif args.require_every_frame:
        expected = [x['source_control_frame'] for x in probe['background_follow_frames']
                    if x['source_control_frame'] >= candidate]
        if expected != list(range(candidate, candidate + len(expected))):
            raise ValueError('recorded-control release frames are not consecutive')
    else:
        expected = [x['source_frame'] for x in probe.get('live_background_observations', [])]
    if not samples or [x['replay_frame'] for x in samples] != expected:
        raise ValueError('scene observation series incomplete')
    report = {'scope': ('recorded-control history through PDM handoff' if args.common_history else
                        'actor comparison after recorded-control scenario release'),
              'training_ready': False, 'actor_mapping': mapping, 'samples': samples,
              'every_released_control_frame': args.require_every_frame,
              'limitations': ['actor correspondence uses unique same-type proximity, not proven identity',
                              'actor enumeration is not atomic with the snapshot',
                              'stationary props and other scenario state are not compared']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'samples': len(samples), 'mapped': len(mapping),
        'unmatched': [[len(s['unmatched_source']), len(s['unmatched_target'])] for s in samples],
        'max_position_m': max((p['position_m'] for s in samples for p in s['pairs']), default=None),
        'max_velocity_mps': max((p['velocity_mps'] for s in samples for p in s['pairs']), default=None),
        **{'max_' + key: max((p[key] for s in samples for p in s['pairs'] if key in p), default=None)
           for key in ('rotation_deg', 'angular_velocity_degps', 'acceleration_mps2')}}))


if __name__ == '__main__':
    main()
