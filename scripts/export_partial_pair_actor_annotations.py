#!/usr/bin/env python3
"""Estimate dynamic actor classes, boxes and LiDAR counts for a partial pair."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.lidar_capture import decode_lidar_points, collector_lidar_spec
from feedback_pipeline.openloop_lidar_calibration import lidar_mount
from feedback_pipeline.partial_pair_actor_annotations import annotate_dynamic_actor, load_vad_mapping
from feedback_pipeline.dynamic_actor_coverage import validate_annotation_coverage


def sha(data):
    return hashlib.sha256(data).hexdigest()


def vector(value, keys):
    return [value[k] for k in keys] if isinstance(value, dict) else list(value)


def canonical(actor, source):
    if not source:
        return actor
    box = actor['bounding_box']
    return {'id': actor['id'], 'type': actor['type'],
            'location': vector(actor['location'], ('x', 'y', 'z')),
            'rotation': vector(actor['rotation_degrees'], ('pitch', 'yaw', 'roll')),
            'velocity': vector(actor['velocity_mps'], ('x', 'y', 'z')),
            'bounding_box': {'location': vector(box['location'], ('x', 'y', 'z')),
                             'extent': vector(box['extent'], ('x', 'y', 'z')),
                             'rotation': vector(box['rotation_degrees'], ('pitch', 'yaw', 'roll'))}}


def cloud(ref):
    data = Path(ref['path']).read_bytes()
    if sha(data) != ref['sha256']:
        raise ValueError('LiDAR digest mismatch')
    return decode_lidar_points(data)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--pair', required=True, type=Path)
    p.add_argument('--vad-config', required=True, type=Path)
    p.add_argument('--source-coverage', type=Path,
                   help='require complete source dynamic-actor coverage within the 100 m export radius')
    p.add_argument('--output', required=True, type=Path)
    args = p.parse_args()
    raw = args.pair.read_bytes()
    pair = json.loads(raw)
    if (pair.get('schema') != 'feedback-partial-reconstruction-pair-merged-v1' or
            pair.get('training_ready') is not False or not pair.get('has_navigation_and_actor_observations')):
        raise ValueError('unsupported partial pair')
    if len(pair.get('samples', [])) != 41:
        raise ValueError('expected 41 paired samples')
    coverage_summary = None
    if args.source_coverage:
        coverage_raw = args.source_coverage.read_bytes()
        coverage_summary = validate_annotation_coverage(json.loads(coverage_raw), pair, sha(raw))
        coverage_summary['sha256'] = sha(coverage_raw)
    mapping = load_vad_mapping(args.vad_config)
    spec = collector_lidar_spec()
    mount = lidar_mount(spec)
    samples = []
    for sample in pair['samples']:
        result = {'original_source_frame': sample['original_source_frame'], 'target_frame': sample['target_frame'],
                  'relative_time_seconds': sample['relative_time_seconds']}
        for label in ('original', 'reconstructed'):
            branch, source = sample[label], label == 'original'
            ego = canonical(branch['ego_state'], source)
            all_actors = branch['actor_states']
            if source:
                ego_id = branch['ego_state']['id']
            else:
                heroes = [a for a in all_actors if a.get('role') == 'hero']
                if len(heroes) != 1:
                    raise ValueError('reconstructed hero is missing or ambiguous')
                ego_id = heroes[0]['id']
            current = cloud(branch['lidar_half_sweeps'][-1])
            merged = cloud(branch['merged_lidar'])
            points = current[:, :3].astype(np.float64) @ mount[:3, :3].T + mount[:3, 3]
            boxes, excluded = [], {'ego': 0, 'non_dynamic': 0, 'outside_100m': 0, 'unmapped_types': 0}
            for item in all_actors:
                if item['id'] == ego_id:
                    excluded['ego'] += 1
                    continue
                if not item['type'].startswith(('vehicle.', 'walker.pedestrian.')):
                    excluded['non_dynamic'] += 1
                    continue
                actor = canonical(item, source)
                if math.dist(actor['location'][:2], ego['location'][:2]) >= 100.:
                    excluded['outside_100m'] += 1
                    continue
                annotation = annotate_dynamic_actor(actor, ego, spec, points, merged[:, :3], mapping)
                if annotation['vad_class'] is None:
                    excluded['unmapped_types'] += 1
                boxes.append(annotation)
            result[label] = {'dynamic_actors': boxes, 'excluded_or_unmapped': excluded}
        samples.append(result)
    report = {'schema': 'feedback-partial-pair-actor-annotations-v1', 'training_ready': False,
              'scope': 'dynamic actor class, box and LiDAR-count estimates; not dataset ground truth',
              'pair_sha256': sha(raw), 'vad_config_sha256': sha(args.vad_config.read_bytes()),
              'source_dynamic_coverage': coverage_summary,
              'box_fields': ['x', 'y', 'z', 'width', 'length', 'height', 'yaw_radians', 'vx', 'vy'],
              'count_conventions': {'current_half_sweep': 'benchmark collector yaw-only actor-origin test',
                                    'merged_diagnostic': 'same test applied to ego-motion-compensated two-sweep cloud'},
              'samples': samples, 'limitations': ['source actor coverage is radius-limited',
                  'actor enumeration and box reads are not atomic', 'point counts use yaw-only actor-origin boxes',
                  'merged counts do not compensate moving actors or per-ray acquisition time',
                  'static mesh assets, traffic controls, visibility and temporal annotations are not assigned',
                  'predicted box conversion is validated only for dynamic vehicles',
                  'class mapping is VAD configuration lookup; unknown types remain unmapped',
                  'not accepted training data or complete scenario reconstruction']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'samples': len(samples), 'original_dynamic': sum(len(x['original']['dynamic_actors']) for x in samples),
                      'reconstructed_dynamic': sum(len(x['reconstructed']['dynamic_actors']) for x in samples),
                      'unmapped_dynamic': sum(x[b]['excluded_or_unmapped']['unmapped_types'] for x in samples for b in ('original', 'reconstructed')),
                      'training_ready': False}))


if __name__ == '__main__':
    main()
