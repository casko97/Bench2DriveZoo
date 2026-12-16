#!/usr/bin/env python3
"""Compare dynamic-actor transforms against a trusted minisplit annotation."""
import argparse
import gzip
import json
from pathlib import Path
import pickle
import sys
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.openloop_actor_geometry import actor_to_mini_world

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--infos', type=Path, required=True, help='trusted pickle')
parser.add_argument('--index', type=int, default=0)
parser.add_argument('--annotation', type=Path, required=True)
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()
with args.infos.open('rb') as stream:
    info = pickle.load(stream)[args.index]
with gzip.open(args.annotation, 'rt') as stream:
    annotation = json.load(stream)
raw = {str(a['id']): a for a in annotation['bounding_boxes']}
basis = np.diag([1., -1., 1., 1.])
comparisons = []
for actor_id, expected in zip(info['gt_ids'], info['npc2world']):
    item = raw.get(str(actor_id))
    if item is None or item.get('class') != 'vehicle' or item.get('state') != 'dynamic':
        continue
    location = dict(zip(('x', 'y', 'z'), item['location']))
    rotation = dict(zip(('pitch', 'roll', 'yaw'), item['rotation']))
    predicted = np.asarray(actor_to_mini_world(location, rotation))
    direct = basis @ np.linalg.inv(np.asarray(item['world2vehicle'])) @ basis
    expected = np.asarray(expected)
    comparisons.append({'id': str(actor_id), 'type': item['type_id'],
        'recorded_inverse_max_element_error': float(np.max(np.abs(direct-expected))),
        'pose_derived_max_element_error': float(np.max(np.abs(predicted-expected)))})
if not comparisons:
    raise ValueError('no matching dynamic vehicles in annotation and info')
report = {'scope': 'one trusted mini sample, dynamic vehicle actor transforms only',
          'training_ready': False, 'index': args.index, 'actors': comparisons,
          'maximum_recorded_inverse_element_error': max(x['recorded_inverse_max_element_error'] for x in comparisons),
          'maximum_pose_derived_element_error': max(x['pose_derived_max_element_error'] for x in comparisons),
          'limitations': ['not a ground-truth box or point-count conversion',
                          'not a bound on other actors, maps or frames', 'no simulator reconstruction validation']}
with args.output.open('x') as out:
    json.dump(report, out, indent=2, allow_nan=False)
    out.write('\n')
print(json.dumps({'actors': len(comparisons), 'maximum_pose_derived_element_error':
                  report['maximum_pose_derived_element_error'], 'output': str(args.output)}))
