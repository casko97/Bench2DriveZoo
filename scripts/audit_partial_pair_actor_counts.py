#!/usr/bin/env python3
"""Compare dynamic actor LiDAR counts at matched pre-handoff states."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.lidar_capture import decode_lidar_points


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ('pair', 'annotations', 'probe', 'output'):
        p.add_argument('--' + arg, required=True, type=Path)
    args = p.parse_args()
    raw, annotations_raw, probe_raw = args.pair.read_bytes(), args.annotations.read_bytes(), args.probe.read_bytes()
    pair, annotations, probe = json.loads(raw), json.loads(annotations_raw), json.loads(probe_raw)
    if (pair.get('schema') != 'feedback-partial-reconstruction-pair-merged-v1' or
            pair.get('training_ready') is not False or annotations.get('pair_sha256') != sha(raw) or
            annotations.get('training_ready') is not False or pair.get('probe_sha256') != sha(probe_raw)):
        raise ValueError('incompatible pair, annotations or probe')
    first = probe['pdm_decisions'][0]['source_frame']
    candidate = next(r for r in probe['background_follow_frames'] if r['source_observed_frame'] == first)
    mapping = {r['source_id']: r['target_id'] for r in candidate['actors']}
    if len(set(mapping.values())) != len(mapping):
        raise ValueError('ambiguous candidate actor mapping')
    annotation_rows = {r['original_source_frame']: r for r in annotations['samples']}
    samples, unresolved = [], []
    for sample in pair['samples']:
        if sample['relative_time_seconds'] > 0:
            continue
        frame = sample['original_source_frame']
        ann = annotation_rows[frame]
        left = {r['id']: r for r in ann['original']['dynamic_actors']}
        right = {r['id']: r for r in ann['reconstructed']['dynamic_actors']}
        source_actors = {r['id']: r for r in sample['original']['actor_states']}
        target_actors = {r['id']: r for r in sample['reconstructed']['actor_states']}
        comparisons = []
        for source_id, a in left.items():
            target_id = mapping.get(source_id)
            if target_id not in right or source_id not in source_actors or target_id not in target_actors:
                unresolved.append({'source_frame': frame, 'source_id': source_id, 'reason': 'no mapped observed actor'})
                continue
            source, target = source_actors[source_id], target_actors[target_id]
            location = [source['location'][k] for k in ('x', 'y', 'z')]
            rotation = [source['rotation_degrees'][k] for k in ('pitch', 'yaw', 'roll')]
            if (source['type'] != target['type'] or math.dist(location, target['location']) > .05 or
                    max(abs((x-y+180) % 360-180) for x, y in zip(rotation, target['rotation'])) > .5):
                raise ValueError('mapped actor type or sampled pose differs')
            b = right[target_id]
            comparisons.append({'source_id': source_id, 'target_id': target_id, 'type': a['type'],
                'source_current_count': a['num_points_current_half_sweep'],
                'target_current_count': b['num_points_current_half_sweep'],
                'source_merged_count': a['num_points_merged_diagnostic'],
                'target_merged_count': b['num_points_merged_diagnostic']})
        histograms = {}
        for label in ('original', 'reconstructed'):
            ref = sample[label]['lidar_half_sweeps'][-1]
            data = Path(ref['path']).read_bytes()
            if sha(data) != ref['sha256']:
                raise ValueError('half-sweep digest mismatch')
            points = decode_lidar_points(data)
            angle = np.degrees(np.arctan2(points[:, 1], points[:, 0]))
            histogram, _ = np.histogram(angle, bins=np.linspace(-180., 180., 13))
            histograms[label] = histogram.tolist()
        samples.append({'source_frame': frame, 'relative_time_seconds': sample['relative_time_seconds'],
                        'matched_actors': comparisons, 'current_sweep_azimuth_bins_30deg': histograms})
    if len(samples) != 11:
        raise ValueError('expected eleven pre-handoff samples')
    all_pairs = [a for s in samples for a in s['matched_actors']]
    if not all_pairs:
        raise ValueError('no matched dynamic actors')
    report = {'scope': 'collector-style point count and current-sweep azimuth comparison; diagnostic only',
              'pair_sha256': sha(raw), 'annotations_sha256': sha(annotations_raw), 'samples': samples,
              'unresolved': unresolved, 'matched_actor_samples': len(all_pairs),
              'maximum_current_count_difference': max(abs(a['source_current_count']-a['target_current_count']) for a in all_pairs),
              'maximum_merged_count_difference': max(abs(a['source_merged_count']-a['target_merged_count']) for a in all_pairs),
              'training_ready': False,
              'limitations': ['actor correspondence is observational and episode-local',
                  'point counts use yaw-only actor-origin boxes and sampled poses',
                  'azimuth histograms reflect scene returns, not every emitted ray',
                  'merged sweeps do not compensate dynamic actors or per-ray acquisition time',
                  'no dataset or reconstruction acceptance is implied']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({key: report[key] for key in ('matched_actor_samples', 'maximum_current_count_difference',
                                                   'maximum_merged_count_difference', 'training_ready')}))


if __name__ == '__main__':
    main()
