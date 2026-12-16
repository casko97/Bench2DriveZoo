#!/usr/bin/env python3
"""Estimate actor labels and counts from a verified diagnostic merged-LiDAR pair."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.lidar_capture import decode_lidar_points
from feedback_pipeline.openloop_lidar_calibration import lidar_mount
from feedback_pipeline.partial_pair_actor_annotations import annotate_dynamic_actor, load_vad_mapping
from feedback_pipeline.vad_observation_replay import read_window
from scripts.export_partial_pair_actor_annotations import canonical


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load_points(path, expected):
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != expected:
        raise ValueError('LiDAR digest mismatch: {}'.format(path))
    return decode_lidar_points(data)


def target_actor(actor, box):
    if actor['id'] != box['id'] or actor['type'] != box['type'] or actor['role'] != box['role']:
        raise ValueError('target actor and live box identity differ')
    bound = box['bounding_box']
    return {'id': actor['id'], 'type': actor['type'], 'location': actor['transform']['location'],
            'rotation': actor['transform']['rotation'], 'velocity': actor['velocity'],
            'bounding_box': {'location': [bound['location'][k] for k in ('x', 'y', 'z')],
                             'rotation': [bound['rotation_degrees'][k] for k in ('pitch', 'yaw', 'roll')],
                             'extent': [bound['extent'][k] for k in ('x', 'y', 'z')]}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ('pair', 'merge-report', 'source-trace', 'target-trace', 'feedback-data', 'vad-config', 'output'):
        parser.add_argument('--' + arg, required=True, type=Path)
    args = parser.parse_args()
    pair, merge = json.loads(args.pair.read_text()), json.loads(args.merge_report.read_text())
    if (pair.get('schema') != 'feedback-diagnostic-event-pair-v2' or pair.get('training_ready') is not False or
            merge.get('schema') != 'feedback-diagnostic-merged-lidar-v1' or merge.get('training_ready') is not False or
            merge.get('pair_sha256') != sha(args.pair) or pair.get('source_trace_sha256') != sha(args.source_trace) or
            pair.get('target_trace_sha256') != sha(args.target_trace) or
            merge.get('source_trace_sha256') != pair['source_trace_sha256'] or
            merge.get('target_trace_sha256') != pair['target_trace_sha256']):
        raise ValueError('pair, merge or trace provenance mismatch')
    source, source_frames, _ = read_trace(args.source_trace)
    target, target_frames, settings = read_trace(args.target_trace)
    if settings.get('control_replay_source_sha256') != pair['source_trace_sha256']:
        raise ValueError('target trace source mismatch')
    window = read_window(args.feedback_data, pair['window_id'])
    specs = [s for s in window['training_round']['configuration']['sensors'] if s.get('id') == 'LIDAR_TOP']
    if len(specs) != 1:
        raise ValueError('LiDAR mount missing or ambiguous')
    spec, mapping = specs[0], load_vad_mapping(args.vad_config)
    mount = lidar_mount(spec)
    saved = {r['frame_number']: r for r in window['frames']}
    worlds = [{r['frame']: r for r in frames} for frames in (source_frames, target_frames)]
    physical = {r['frame']: r for r in target if r['kind'] == 'diagnostic_physical_observation'}
    pairs = {r['source_frame']: r for r in pair['frames']}
    merged = {r['source_frame']: r for r in merge['samples']}
    if len(pairs) != len(pair['frames']) or len(merged) != len(merge['samples']) or not set(merged) <= set(pairs):
        raise ValueError('duplicate or unmatched sample frames')
    results = []
    for frame in sorted(merged):
        sample, sweeps = pairs[frame], merged[frame]
        target_frame = sample['target_frame']
        if sweeps['target_frame'] != target_frame:
            raise ValueError('merged frame mapping mismatch')
        sf, tf = worlds[0][frame], worlds[1][target_frame]
        obs = physical[target_frame]
        if (sf.get('end_frame') != frame or tf.get('end_frame') != target_frame or sf.get('failures') or
                tf.get('failures') or obs.get('source_frame') != frame or not obs.get('same_frame') or obs.get('failures')):
            raise ValueError('invalid sampled frame or physical observations')
        src_actor = {a['id']: a for a in sf['actors']}
        dst_actor = {a['id']: a for a in tf['actors']}
        boxes = {a['id']: a for a in obs['actors']}
        if len(src_actor) != len(sf['actors']) or len(dst_actor) != len(tf['actors']) or len(boxes) != len(obs['actors']):
            raise ValueError('duplicate actor ID')
        source_ego = canonical(saved[frame]['ego_state'], True)
        if (source_ego['id'] != sf['ego_id'] or source_ego['id'] not in src_actor or
                source_ego['type'] != src_actor[source_ego['id']]['type'] or
                math.dist(source_ego['location'], src_actor[source_ego['id']]['transform']['location']) > .05):
            raise ValueError('source ego observation differs from trace')
        target_ego = target_actor(dst_actor[tf['ego_id']], boxes[tf['ego_id']])
        branches = {}
        for label in ('original', 'diagnostic'):
            branch, item = sample[label], sweeps['branches'][label]
            if Path(item['file']).name != item['file']:
                raise ValueError('invalid merged LiDAR path')
            current = load_points(Path(branch['lidar']['path']), branch['lidar']['sha256'])
            merged_cloud = load_points(args.merge_report.parent / item['file'], item['sha256'])
            if len(merged_cloud) != item['points']:
                raise ValueError('merged LiDAR point count mismatch')
            current_ego = current[:, :3].astype(np.float64) @ mount[:3, :3].T + mount[:3, 3]
            ego = source_ego if label == 'original' else target_ego
            actors, unsupported = [], []
            if label == 'original':
                for a in saved[frame]['actor_states']:
                    if a['id'] == sf['ego_id'] or not a['type'].startswith(('vehicle.', 'walker.pedestrian.')):
                        continue
                    trace = src_actor.get(a['id'])
                    if trace is None or trace['type'] != a['type'] or math.dist(
                            [a['location'][k] for k in ('x', 'y', 'z')], trace['transform']['location']) > .05:
                        unsupported.append({'id': a['id'], 'reason': 'source actor observation unavailable or different'})
                        continue
                    actors.append(canonical(a, True))
            else:
                for a in tf['actors']:
                    if a['id'] == tf['ego_id'] or not a['type'].startswith(('vehicle.', 'walker.pedestrian.')):
                        continue
                    if a['id'] not in boxes:
                        unsupported.append({'id': a['id'], 'reason': 'target box unavailable'})
                        continue
                    actors.append(target_actor(a, boxes[a['id']]))
            in_range = [a for a in actors if math.dist(a['location'][:2], ego['location'][:2]) < 100.]
            annotations = [annotate_dynamic_actor(a, ego, spec, current_ego, merged_cloud[:, :3], mapping)
                           for a in in_range]
            branches[label] = {'dynamic_actors': annotations, 'unsupported': unsupported,
                               'outside_100m': len(actors) - len(in_range),
                               'unmapped_types': sum(a['vad_class'] is None for a in annotations)}
        results.append({'source_frame': frame, 'target_frame': target_frame,
                        'relative_seconds': sample['relative_seconds'], **branches})
    output = {'schema': 'feedback-diagnostic-merged-actor-annotations-v1', 'training_ready': False,
              'scope': 'dynamic actor estimates from diagnostic two-sweep clouds; not ground truth',
              'pair_sha256': sha(args.pair), 'merge_report_sha256': sha(args.merge_report),
              'vad_config_sha256': sha(args.vad_config), 'samples': results, 'omitted': merge['omitted'],
              'limitations': ['source actor coverage is radius-limited', 'actor and box reads are not atomic',
                  'counts use yaw-only actor-origin boxes and do not compensate moving actors or per-ray timing',
                  'class names are config lookups; static objects, visibility and temporal targets are incomplete',
                  'not an accepted simulator reconstruction or dataset']}
    with args.output.open('x') as stream:
        json.dump(output, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print(json.dumps({'samples': len(results), 'omitted': len(merge['omitted']),
                      'original_actors': sum(len(r['original']['dynamic_actors']) for r in results),
                      'diagnostic_actors': sum(len(r['diagnostic']['dynamic_actors']) for r in results),
                      'unsupported': sum(len(r[b]['unsupported']) for r in results for b in ('original', 'diagnostic')),
                      'training_ready': False}))


if __name__ == '__main__':
    main()
