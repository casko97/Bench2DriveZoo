#!/usr/bin/env python3
"""Compare a dynamic-vehicle box formula against trusted mini annotations."""
import argparse
import gzip
import json
from pathlib import Path
import pickle
import sys
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.openloop_actor_geometry import predicted_lidar_box

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('--infos', type=Path, required=True, help='trusted pickle')
p.add_argument('--data-root', type=Path, required=True)
p.add_argument('--start', type=int, default=0)
p.add_argument('--count', type=int, default=20)
p.add_argument('--output', type=Path, required=True)
args = p.parse_args()
if args.start < 0 or args.count <= 0:
    p.error('invalid sample range')
with args.infos.open('rb') as stream:
    infos = pickle.load(stream)
if args.start + args.count > len(infos):
    raise ValueError('sample range exceeds info file')
basis = np.diag([1., -1., 1., 1.])
rows = []
for index in range(args.start, args.start + args.count):
    info = infos[index]
    path = args.data_root / info['folder'] / 'anno' / '{:05d}.json.gz'.format(info['frame_idx'])
    with gzip.open(path, 'rt') as stream:
        raw = json.load(stream)
    actors = {str(a['id']): a for a in raw['bounding_boxes']}
    world2lidar = np.asarray(info['sensors']['LIDAR_TOP']['world2lidar'])
    for actor_id, expected in zip(info['gt_ids'], info['gt_boxes']):
        actor = actors.get(str(actor_id))
        if actor is None or actor.get('class') != 'vehicle' or actor.get('state') != 'dynamic':
            continue
        npc2world = basis @ np.linalg.inv(np.asarray(actor['world2vehicle'])) @ basis
        predicted = np.asarray(predicted_lidar_box(world2lidar, npc2world, actor['center'],
                                                    actor['extent'], actor['speed']))
        delta = predicted - np.asarray(expected)
        delta[6] = (delta[6] + np.pi) % (2*np.pi) - np.pi
        rows.append({'index': index, 'frame_idx': info['frame_idx'], 'id': str(actor_id),
                     'absolute_error': np.abs(delta).tolist()})
if not rows:
    raise ValueError('no matching dynamic vehicle boxes')
errors = np.asarray([row['absolute_error'] for row in rows])
report = {'scope': 'trusted mini dynamic vehicles only; measured input transforms and forward speed',
          'training_ready': False, 'samples': args.count, 'actors': len(rows),
          'field_order': ['x', 'y', 'z', 'width', 'length', 'height', 'yaw_radians', 'vx', 'vy'],
          'max_absolute_error': errors.max(axis=0).tolist(), 'mean_absolute_error': errors.mean(axis=0).tolist(),
          'rows': rows, 'limitations': ['single consecutive dataset segment and dynamic vehicles only',
              'yaw is compared modulo 2 pi', 'no LiDAR point count, visibility or class mapping validation',
              'recorded ground-truth matrices are inputs, unlike predicted event transforms']}
with args.output.open('x') as out:
    json.dump(report, out, indent=2, allow_nan=False)
    out.write('\n')
print(json.dumps({'actors': len(rows), 'max_absolute_error': report['max_absolute_error'], 'output': str(args.output)}))
