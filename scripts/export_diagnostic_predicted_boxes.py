#!/usr/bin/env python3
"""Derive incomplete vehicle boxes using a modeled minisplit LiDAR mount."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.openloop_actor_geometry import predicted_lidar_box

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('--pair', type=Path, required=True)
p.add_argument('--actor-sidecar', type=Path, required=True)
p.add_argument('--output', type=Path, required=True)
args = p.parse_args()
pair_bytes = args.pair.read_bytes()
pair = json.loads(pair_bytes)
sidecar = json.loads(args.actor_sidecar.read_text())
if (pair.get('training_ready') is not False or sidecar.get('training_ready') is not False or
        sidecar.get('pair_sha256') != hashlib.sha256(pair_bytes).hexdigest()):
    raise ValueError('sidecar or pair mismatch')
if len(pair['frames']) != len(sidecar['samples']):
    raise ValueError('sidecar sample count differs')
# This is the mini sample's LIDAR_TOP mount. No LiDAR was captured here.
lidar2ego = np.array([[0., 1., 0., -.39], [-1., 0., 0., 0.],
                      [0., 0., 1., 1.84], [0., 0., 0., 1.]])
basis = np.diag([1., -1., 1., 1.])
result = []
for frame, actors in zip(pair['frames'], sidecar['samples']):
    if (frame['source_frame'], frame['target_frame']) != (actors['source_frame'], actors['target_frame']):
        raise ValueError('sidecar frame mapping differs')
    output = {'source_frame': frame['source_frame'], 'target_frame': frame['target_frame'],
              'relative_seconds': frame['relative_seconds']}
    for pair_branch, actor_branch in (('original', 'original'), ('diagnostic', 'diagnostic')):
        world2lidar = np.linalg.solve(lidar2ego, np.asarray(frame[pair_branch]['world2ego_predicted']))
        boxes, unsupported = [], []
        for actor in actors[actor_branch]:
            if not actor['type'].startswith('vehicle.'):
                unsupported.append({'id': actor['id'], 'reason': 'dynamic vehicle conversion only'})
                continue
            box = actor['bounding_box_carla']
            if any(abs(box['rotation_degrees'][key]) > 1e-5 for key in ('pitch', 'roll', 'yaw')):
                unsupported.append({'id': actor['id'], 'reason': 'nonzero local bounding-box rotation'})
                continue
            npc = np.asarray(actor['npc2world_predicted'])
            carla = basis @ npc @ basis
            center = (carla @ np.array([box['location'][k] for k in ('x', 'y', 'z')] + [1.]))[:3]
            velocity = np.array([actor['velocity_world_carla_mps'][k] for k in ('x', 'y', 'z')])
            forward_speed = float(velocity @ carla[:3, 0])
            value = predicted_lidar_box(world2lidar, npc, center,
                [box['extent'][k] for k in ('x', 'y', 'z')], forward_speed)
            boxes.append({'id': actor['id'], 'type': actor['type'], 'predicted_box': value,
                          'num_points': None, 'visibility': None})
        output[pair_branch] = {'boxes': boxes, 'unsupported': unsupported}
    result.append(output)
report = {'schema': 'feedback-diagnostic-predicted-boxes-v1', 'training_ready': False,
          'scope': 'dynamic vehicle box estimates in a modeled mini LiDAR coordinate frame',
          'field_order': ['x', 'y', 'z', 'width', 'length', 'height', 'yaw_radians', 'vx', 'vy'],
          'modeled_lidar2ego': lidar2ego.tolist(), 'samples': result,
          'limitations': ['no LiDAR was recorded; mount is modeled from one mini configuration',
              'source actor list is radius limited', 'box pose and class/visibility semantics remain unvalidated',
              'num_points is unknown, not zero', 'no simulator reconstruction or safety acceptance']}
with args.output.open('x') as out:
    json.dump(report, out, indent=2, allow_nan=False)
    out.write('\n')
print(json.dumps({'samples': len(result), 'original_boxes': sum(len(x['original']['boxes']) for x in result),
                  'diagnostic_boxes': sum(len(x['diagnostic']['boxes']) for x in result),
                  'unsupported': sum(len(x[b]['unsupported']) for x in result for b in ('original', 'diagnostic')),
                  'output': str(args.output), 'training_ready': False}))
