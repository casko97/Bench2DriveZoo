#!/usr/bin/env python3
"""Locate unmatched source LiDAR returns relative to recorded actor boxes."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.lidar_capture import decode_lidar_points, collector_lidar_spec
from feedback_pipeline.openloop_camera_calibration import carla_transform_matrix
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore

p = argparse.ArgumentParser(description=__doc__)
for arg in ('source-bundle', 'source-trace', 'target-trace', 'feedback-data', 'capture', 'output'):
    p.add_argument('--' + arg, required=True, type=Path)
p.add_argument('--point-distance', type=float, default=.1)
p.add_argument('--box-margin', type=float, default=.3)
args = p.parse_args()
if not np.isfinite(args.point_distance) or args.point_distance <= 0 or not np.isfinite(args.box_margin) or args.box_margin < 0:
    raise ValueError('invalid comparison thresholds')
bundle = json.loads(args.source_bundle.read_text())
digest = hashlib.sha256(args.source_trace.read_bytes()).hexdigest()
if bundle['trace_sha256'] != digest:
    raise ValueError('source trace mismatch')
source, source_world, _ = read_trace(args.source_trace)
target, target_world, settings = read_trace(args.target_trace)
if settings.get('control_replay_source_sha256') != digest:
    raise ValueError('replay source mismatch')
manifest = json.loads((args.capture / 'manifest.json').read_text())
sf, tf = manifest['source_frame'], manifest['target_frame']
if sf != bundle['candidate_frame']:
    raise ValueError('candidate frame mismatch')
markers = [r for r in target if r['kind'] == 'replayed_control' and r['source_frame'] == sf and r['frame'] == tf]
if len(markers) != 1:
    raise ValueError('candidate replay mapping missing')
src = next(r for r in source_world if r['frame'] == sf)
dst = next(r for r in target_world if r['frame'] == tf)
left = {a['id']: a for a in src['actors']}
right = {a['id']: a for a in dst['actors']}
if len(left) != len(src['actors']) or len(right) != len(dst['actors']):
    raise ValueError('duplicate actor ids')
with ReadOnlyFeedbackStore(args.feedback_data) as store:
    anchor = store.get(bundle['anchor_id'])
    frame = store.get(anchor.frame_id)
    if frame.frame_number != sf:
        raise ValueError('stored anchor mismatch')
    source_points = decode_lidar_points(store.read_artifact(frame.artifacts['LIDAR_TOP']))
    ego = frame.ego_state
    stored_actors = frame.actor_states
if (src['ego_id'] != dst['ego_id'] or src['ego_id'] != ego['id'] or src['ego_id'] not in left or
        src['ego_id'] not in right or left[src['ego_id']]['transform'] != right[dst['ego_id']]['transform']):
    raise ValueError('source and replay ego pose differs or is unavailable')
ego_location = ego['location']
if np.linalg.norm(np.array([ego_location['x'], ego_location['y'], ego_location['z']]) -
                  np.asarray(left[src['ego_id']]['transform']['location'])) > .05:
    raise ValueError('stored ego pose differs from trace')
data = (args.capture / 'LIDAR_TOP.npy').read_bytes()
item = manifest['lidar']
if item['file'] != 'LIDAR_TOP.npy' or item['sensor_frame'] != tf or hashlib.sha256(data).hexdigest() != item['npy_sha256']:
    raise ValueError('replay LiDAR artifact mismatch')
target_points = decode_lidar_points(data)
for points, events, n in ((source_points, source, sf), (target_points, target, tf)):
    obs = [r for r in events if r['kind'] == 'observation' and r['frame'] == n]
    if len(obs) != 1 or obs[0]['sensors']['LIDAR_TOP']['sha256'] != hashlib.sha256(points.tobytes()).hexdigest():
        raise ValueError('LiDAR trace hash mismatch')
nearest = cKDTree(target_points[:, :3]).query(source_points[:, :3], k=1)[0]
unmatched = nearest > args.point_distance
spec = collector_lidar_spec()
ego_matrix = carla_transform_matrix(ego['location'], ego['rotation_degrees'])
mount = carla_transform_matrix({k: spec[k] for k in ('x', 'y', 'z')},
                               {k: spec[k] for k in ('pitch', 'roll', 'yaw')})
points_world = (ego_matrix @ mount @ np.c_[source_points[:, :3], np.ones(len(source_points))].T).T[:, :3]
category_masks = {'vehicle': np.zeros(len(source_points), dtype=bool),
                  'pedestrian': np.zeros(len(source_points), dtype=bool),
                  'static_prop': np.zeros(len(source_points), dtype=bool)}
actor_rows, skipped = [], []
for actor in stored_actors:
    kind = ('vehicle' if actor['type'].startswith('vehicle.') else
            'pedestrian' if actor['type'].startswith('walker.pedestrian.') else
            'static_prop' if actor['type'].startswith('static.') else None)
    if kind is None:
        continue
    a, b = left.get(actor['id']), right.get(actor['id'])
    if (a is None or b is None or a['type'] != actor['type'] or
            (a['type'], a['role']) != (b['type'], b['role'])):
        skipped.append({'id': actor['id'], 'reason': 'no matching observed actor'})
        continue
    if any(max(abs(x-y) for x, y in zip(a[key], b[key])) > 1e-6 for key in ('velocity', 'angular_velocity')) or a['transform'] != b['transform']:
        skipped.append({'id': actor['id'], 'reason': 'source and replay sampled actor motion differs'})
        continue
    loc = actor['location']
    if np.linalg.norm(np.array([loc['x'], loc['y'], loc['z']]) - np.array(a['transform']['location'])) > .05:
        skipped.append({'id': actor['id'], 'reason': 'stored actor pose differs from trace'})
        continue
    box = actor['bounding_box']
    world_box = carla_transform_matrix(loc, actor['rotation_degrees']) @ carla_transform_matrix(
        box['location'], box['rotation_degrees'])
    local = (np.linalg.inv(world_box) @ np.c_[points_world, np.ones(len(points_world))].T).T[:, :3]
    extent = np.array([box['extent'][key] for key in ('x', 'y', 'z')])
    distance = np.linalg.norm(np.maximum(np.abs(local) - extent, 0.), axis=1)
    near = distance <= args.box_margin
    category_masks[kind] |= near
    if (near & unmatched).any():
        actor_rows.append({'id': actor['id'], 'type': actor['type'], 'category': kind,
                           'near_points': int(near.sum()), 'near_unmatched': int((near & unmatched).sum())})
union = np.logical_or.reduce(list(category_masks.values()))
report = {'scope': 'one source sweep; unmatched XYZ points near recorded source actor boxes',
    'training_ready': False, 'source_frame': sf, 'target_frame': tf, 'source_points': len(source_points),
    'target_points': len(target_points), 'point_distance_m': args.point_distance, 'box_margin_m': args.box_margin,
    'unmatched_points': int(unmatched.sum()), 'unmatched_near_any_box': int((unmatched & union).sum()),
    'unmatched_not_near_observed_boxes': int((unmatched & ~union).sum()),
    'categories': {k: {'near_points': int(mask.sum()), 'near_unmatched': int((mask & unmatched).sum())}
                   for k, mask in category_masks.items()}, 'actors_with_near_unmatched': actor_rows,
    'skipped_actors': skipped,
    'limitations': ['nearby bounding boxes do not prove which object generated a return',
        'stored actors are radius-limited; map geometry and traffic-light boxes are not covered',
        'ego and sensor pose are predicted from a rigid configured mount',
        'same-ID actor matching does not prove identity and live reads are not atomic',
        'nearest neighbor threshold does not identify ray correspondences',
        'no scenario, sensor equivalence or training acceptance']}
with args.output.open('x') as out:
    json.dump(report, out, indent=2, allow_nan=False)
    out.write('\n')
print(json.dumps({k: v for k, v in report.items() if k != 'actors_with_near_unmatched'}))
