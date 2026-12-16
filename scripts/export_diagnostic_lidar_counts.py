#!/usr/bin/env python3
"""Estimate collector-style dynamic-vehicle point counts for a diagnostic pair."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.diagnostic_lidar_pair import verify_lidar_pair
from feedback_pipeline.lidar_capture import decode_lidar_points
from feedback_pipeline.lidar_point_count import count_vehicle_points
from feedback_pipeline.openloop_camera_calibration import carla_transform_matrix
from feedback_pipeline.vad_observation_replay import read_window


def transform(actor):
    t = actor['transform']
    return carla_transform_matrix(dict(zip(('x', 'y', 'z'), t['location'])),
                                  dict(zip(('pitch', 'yaw', 'roll'), t['rotation'])))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ('pair', 'source-trace', 'target-trace', 'feedback-data', 'capture', 'output'):
        p.add_argument('--' + arg, required=True, type=Path)
    args = p.parse_args()
    sha = lambda path: hashlib.sha256(path.read_bytes()).hexdigest()
    pair = json.loads(args.pair.read_text())
    if (pair.get('schema') != 'feedback-diagnostic-event-pair-v2' or pair.get('training_ready') is not False or
            pair.get('includes_lidar') is not True or pair['source_trace_sha256'] != sha(args.source_trace) or
            pair['target_trace_sha256'] != sha(args.target_trace)):
        raise ValueError('invalid pair or trace digest')
    src, source_frames, source_settings = read_trace(args.source_trace)
    dst, target_frames, settings = read_trace(args.target_trace)
    if (source_settings.get('diagnostic_lidar') is not True or settings.get('diagnostic_lidar') is not True or
            settings.get('control_replay_source_sha256') != pair['source_trace_sha256']):
        raise ValueError('LiDAR trace provenance mismatch')
    window = read_window(args.feedback_data, pair['window_id'])
    sensors = [s for s in window['training_round']['configuration']['sensors'] if s.get('id') == 'LIDAR_TOP']
    if (len(sensors) != 1 or sensors[0].get('type') != 'sensor.lidar.ray_cast' or
            any(sensors[0].get(k) != 0 for k in ('pitch', 'roll', 'yaw'))):
        raise ValueError('point count requires the collector zero-rotation LiDAR mount')
    translation = np.array([sensors[0][k] for k in ('x', 'y', 'z')], dtype=np.float64)
    if not np.isfinite(translation).all():
        raise ValueError('invalid sensor translation')
    stored = {r['frame_number']: r for r in window['frames']}
    worlds = [{r['frame']: r for r in frames} for frames in (source_frames, target_frames)]
    observations = [{r['frame']: r for r in records if r['kind'] == 'observation'} for records in (src, dst)]
    physical = {r['frame']: r for r in dst if r['kind'] == 'diagnostic_physical_observation'}
    markers = {r['frame']: r for r in dst if r['kind'] == 'diagnostic_pdm_video_frame'}
    capture_rows = [json.loads(line) for line in (args.capture / 'frames.jsonl').read_text().splitlines()]
    captures = {r['source_frame']: r for r in capture_rows}
    if len(captures) != len(capture_rows):
        raise ValueError('duplicate capture source frame')
    samples = []
    for sample in pair['frames']:
        sf, tf = sample['source_frame'], sample['target_frame']
        source, target = worlds[0][sf], worlds[1][tf]
        obs = physical[tf]
        if (markers.get(tf, {}).get('source_frame') != sf or captures[sf]['target_frame'] != tf or
                source['end_frame'] != sf or target['end_frame'] != tf or source['failures'] or target['failures'] or
                obs.get('source_frame') != sf or obs.get('frame') != tf or obs.get('ego_id') != target['ego_id'] or
                obs.get('schema') != 'feedback-diagnostic-physical-v1' or not obs.get('same_frame') or obs.get('failures') or
                obs.get('training_ready') is not False):
            raise ValueError('frame mapping or physical observations invalid')
        saved = stored[sf]
        ref = saved['artifacts']['LIDAR_TOP']
        lidar_item = captures[sf]['lidar']
        source_ref, target_ref = verify_lidar_pair(args.feedback_data, args.capture, sf, tf, ref, lidar_item,
            observations[0][sf]['sensors']['LIDAR_TOP'], observations[1][tf]['sensors']['LIDAR_TOP'])
        if sample['original']['lidar'] != source_ref or sample['diagnostic']['lidar'] != target_ref:
            raise ValueError('pair LiDAR references differ')
        point_sets = [decode_lidar_points(Path(x['path']).read_bytes())[:, :3].astype(np.float64) + translation
                      for x in (source_ref, target_ref)]
        source_actors = {a['id']: a for a in source['actors']}
        target_actors = {a['id']: a for a in target['actors']}
        boxes = {a['id']: a for a in obs['actors']}
        if len(boxes) != len(obs['actors']) or len(source_actors) != len(source['actors']) or len(target_actors) != len(target['actors']):
            raise ValueError('duplicate actor id')
        ego_saved = saved['ego_state']
        ego_trace = source_actors[source['ego_id']]
        ego_loc = ego_saved['location']
        ego_rot = ego_saved['rotation_degrees']
        if (ego_saved['id'] != source['ego_id'] or ego_saved['type'] != ego_trace['type'] or
                math.dist([ego_loc[k] for k in ('x', 'y', 'z')], ego_trace['transform']['location']) > .05 or
                max(abs((ego_rot[k]-v+180)%360-180) for k, v in zip(('pitch', 'yaw', 'roll'),
                    ego_trace['transform']['rotation'])) > .5):
            raise ValueError('source ego pose differs from trace')
        source_boxes, unsupported = {}, []
        for actor in saved['actor_states']:
            if not actor['type'].startswith('vehicle.') or actor['id'] == source['ego_id']:
                continue
            trace = source_actors.get(actor['id'])
            pos = actor['location']
            if (trace is None or trace['type'] != actor['type'] or
                    math.dist([pos[k] for k in ('x', 'y', 'z')], trace['transform']['location']) > .05 or
                    max(abs((actor['rotation_degrees'][k]-v+180)%360-180) for k, v in
                        zip(('pitch', 'yaw', 'roll'), trace['transform']['rotation'])) > .5):
                unsupported.append({'branch': 'original', 'id': actor['id'], 'reason': 'source actor pose mismatch'})
                continue
            source_boxes[actor['id']] = actor['bounding_box']
        results = []
        for branch, world, actors, branch_boxes, points in (
                ('original', source, source_actors, source_boxes, point_sets[0]),
                ('diagnostic', target, target_actors, boxes, point_sets[1])):
            ego = actors[world['ego_id']]
            ego_matrix = transform(ego)
            rows = []
            candidates = source_boxes.keys() if branch == 'original' else actors.keys()
            for actor_id in candidates:
                actor = actors[actor_id]
                if actor_id == world['ego_id'] or not actor['type'].startswith('vehicle.'):
                    continue
                box_row = branch_boxes.get(actor_id)
                if box_row is None or (branch == 'diagnostic' and
                        (box_row['type'], box_row['role']) != (actor['type'], actor['role'])):
                    unsupported.append({'branch': branch, 'id': actor_id, 'reason': 'vehicle box unavailable'})
                    continue
                box = box_row['bounding_box'] if branch == 'diagnostic' else box_row
                extent = [box['extent'][k] for k in ('x', 'y', 'z')]
                count = count_vehicle_points(points, ego_matrix, transform(actor),
                    math.radians(actor['transform']['rotation'][1]),
                    math.radians(ego['transform']['rotation'][1]), extent)
                rows.append({'id': actor_id, 'type': actor['type'], 'num_points_predicted': count})
            results.append(rows)
        samples.append({'source_frame': sf, 'target_frame': tf, 'relative_seconds': sample['relative_seconds'],
                        'original': results[0], 'diagnostic': results[1], 'unsupported': unsupported})
    report = {'schema': 'feedback-diagnostic-lidar-counts-v1', 'training_ready': False,
              'pair_sha256': sha(args.pair), 'samples': samples,
              'limitations': ['source actor list is radius-limited; target actors use trace coverage',
                  'box reads and snapshot observations are not atomic',
                  'collector yaw-only actor-origin point test is not a precise bounding-box intersection',
                  'captured sweeps are 20 Hz half-sweeps and not validated as minisplit-equivalent',
                  'only dynamic vehicles are counted; static objects, walkers and visibility are not covered',
                  'counts and dataset acceptance remain diagnostic']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'samples': len(samples), 'original_vehicles': sum(len(s['original']) for s in samples),
                      'diagnostic_vehicles': sum(len(s['diagnostic']) for s in samples),
                      'unsupported': sum(len(s['unsupported']) for s in samples), 'training_ready': False}))


if __name__ == '__main__':
    main()
