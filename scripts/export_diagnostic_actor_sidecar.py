#!/usr/bin/env python3
"""Export observed actor transforms and raw boxes alongside a diagnostic pair."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.openloop_actor_geometry import actor_to_mini_world
from feedback_pipeline.vad_observation_replay import read_window


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ('pair', 'source-trace', 'target-trace', 'feedback-data', 'output'):
        p.add_argument('--' + arg, type=Path, required=True)
    args = p.parse_args()
    pair = json.loads(args.pair.read_text())
    digest = lambda path: hashlib.sha256(path.read_bytes()).hexdigest()
    if (pair.get('schema') not in ('feedback-diagnostic-event-pair-v1', 'feedback-diagnostic-event-pair-v2') or
            pair.get('training_ready') is not False or
            pair['source_trace_sha256'] != digest(args.source_trace) or pair['target_trace_sha256'] != digest(args.target_trace)):
        raise ValueError('pair or trace digest mismatch')
    _, source_frames, _ = read_trace(args.source_trace)
    target, target_frames, settings = read_trace(args.target_trace)
    if settings.get('control_replay_source_sha256') != pair['source_trace_sha256']:
        raise ValueError('target source trace mismatch')
    window = read_window(args.feedback_data, pair['window_id'])
    source_stored = {r['frame_number']: r for r in window['frames']}
    source_world = {r['frame']: r for r in source_frames}
    target_world = {r['frame']: r for r in target_frames}
    physical = {r['frame']: r for r in target if r['kind'] == 'diagnostic_physical_observation'}
    samples = []
    for sample in pair['frames']:
        n, t = sample['source_frame'], sample['target_frame']
        saved, source_frame, target_frame, obs = source_stored[n], source_world[n], target_world[t], physical[t]
        if (obs['source_frame'] != n or obs['frame'] != t or not obs['same_frame'] or obs['failures'] or
                obs.get('training_ready') is not False):
            raise ValueError('invalid physical observation')
        source_actors = {a['id']: a for a in source_frame['actors']}
        target_actors = {a['id']: a for a in target_frame['actors']}
        target_boxes = {a['id']: a for a in obs['actors']}
        if (len(source_actors) != len(source_frame['actors']) or len(target_actors) != len(target_frame['actors']) or
                len(target_boxes) != len(obs['actors'])):
            raise ValueError('duplicate actor id')
        original, diagnostic, unsupported = [], [], []
        for actor in saved['actor_states']:
            if not actor['type'].startswith(('vehicle.', 'walker.pedestrian.')):
                continue
            trace = source_actors.get(actor['id'])
            if trace is None or trace['type'] != actor['type']:
                unsupported.append({'branch': 'original', 'id': actor['id'], 'reason': 'source trace actor unavailable'})
                continue
            location = actor['location']
            if math.dist([location['x'], location['y'], location['z']], trace['transform']['location']) > .05:
                raise ValueError('source actor pose mismatch')
            original.append({'id': actor['id'], 'type': actor['type'], 'role': trace['role'],
                'npc2world_predicted': actor_to_mini_world(location, actor['rotation_degrees']),
                'bounding_box_carla': actor['bounding_box'], 'velocity_world_carla_mps': actor['velocity_mps']})
        for actor in target_frame['actors']:
            if actor['id'] == target_frame['ego_id'] or not actor['type'].startswith(('vehicle.', 'walker.pedestrian.')):
                continue
            box = target_boxes.get(actor['id'])
            if box is None or box['type'] != actor['type'] or box['role'] != actor['role']:
                unsupported.append({'branch': 'diagnostic', 'id': actor['id'], 'reason': 'live box unavailable'})
                continue
            location = dict(zip(('x', 'y', 'z'), actor['transform']['location']))
            rotation = dict(zip(('pitch', 'yaw', 'roll'), actor['transform']['rotation']))
            diagnostic.append({'id': actor['id'], 'type': actor['type'], 'role': actor['role'],
                'npc2world_predicted': actor_to_mini_world(location, rotation),
                'bounding_box_carla': box['bounding_box'],
                'velocity_world_carla_mps': dict(zip(('x', 'y', 'z'), actor['velocity']))})
        samples.append({'source_frame': n, 'target_frame': t, 'relative_seconds': sample['relative_seconds'],
                        'original': original, 'diagnostic': diagnostic, 'unsupported': unsupported})
    output = {'schema': 'feedback-diagnostic-actor-sidecar-v1', 'training_ready': False,
        'pair_sha256': digest(args.pair), 'samples': samples,
        'scope': 'observed dynamic actors and predicted mini-world transforms; not open-loop annotations',
        'missing': ['dataset box coordinates and class mapping', 'LiDAR point counts and visibility',
                    'static actors and traffic controls', 'temporal annotation targets'],
        'limitations': ['source actors are radius-limited', 'live box reads are not atomic',
                        'same frame does not establish renderer timing', 'actor identities are episode-local',
                        'dataset acceptance and reconstruction validation are not established']}
    with args.output.open('x') as out:
        json.dump(output, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'output': str(args.output), 'samples': len(samples),
        'original_actor_observations': sum(len(r['original']) for r in samples),
        'diagnostic_actor_observations': sum(len(r['diagnostic']) for r in samples),
        'unsupported': sum(len(r['unsupported']) for r in samples), 'training_ready': False}))


if __name__ == '__main__':
    main()
