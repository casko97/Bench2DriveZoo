#!/usr/bin/env python3
"""Compare saved mini LiDAR point counts against raw vehicle annotations."""
import argparse
import gzip
import json
import math
from pathlib import Path
import pickle
import sys
import laspy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.lidar_point_count import count_vehicle_points

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('--infos', type=Path, required=True, help='trusted pickle')
p.add_argument('--data-root', type=Path, required=True)
p.add_argument('--start', type=int, default=0)
p.add_argument('--count', type=int, default=20)
p.add_argument('--output', type=Path, required=True)
args = p.parse_args()
with args.infos.open('rb') as stream:
    infos = pickle.load(stream)
if args.start < 0 or args.count <= 0 or args.start + args.count > len(infos):
    raise ValueError('invalid sample range')
results = []
for index in range(args.start, args.start + args.count):
    info = infos[index]
    directory = args.data_root / info['folder']
    number = info['frame_idx']
    with gzip.open(directory / 'anno' / '{:05d}.json.gz'.format(number), 'rt') as stream:
        annotation = json.load(stream)
    cloud = laspy.read(directory / 'lidar' / '{:05d}.laz'.format(number))
    points = np.column_stack((cloud.x, cloud.y, cloud.z))
    ego = next(a for a in annotation['bounding_boxes'] if a['class'] == 'ego_vehicle')
    ego_matrix = np.linalg.inv(np.asarray(ego['world2ego']))
    for actor in annotation['bounding_boxes']:
        if actor.get('class') != 'vehicle' or actor.get('state') != 'dynamic':
            continue
        predicted = count_vehicle_points(points, ego_matrix, np.linalg.inv(np.asarray(actor['world2vehicle'])),
            math.radians(actor['rotation'][2]), math.radians(ego['rotation'][2]), actor['extent'])
        actual = actor['num_points']
        results.append({'index': index, 'frame': number, 'id': actor['id'], 'recorded': actual,
                        'recomputed': predicted, 'difference': predicted - actual})
if not results:
    raise ValueError('no dynamic vehicle annotations found')
errors = [abs(r['difference']) for r in results]
report = {'scope': 'saved quantized mini LiDAR and dynamic-vehicle collector annotations',
          'training_ready': False, 'frames': args.count, 'actors': len(results),
          'exact_matches': sum(e == 0 for e in errors), 'max_absolute_difference': max(errors),
          'results': results, 'limitations': ['stored LAZ coordinates are quantized to 1 mm',
              'this tests dynamic vehicles only and does not validate reconstruction or sensor capture',
              'point counts use the collector actor-origin yaw-only box test, not precise 3D overlap']}
with args.output.open('x') as out:
    json.dump(report, out, indent=2, allow_nan=False)
    out.write('\n')
print(json.dumps({'actors': len(results), 'exact_matches': report['exact_matches'],
                  'max_absolute_difference': report['max_absolute_difference'], 'output': str(args.output)}))
