#!/usr/bin/env python3
"""Compare derived LiDAR transforms with raw and converted mini annotations."""
import argparse
import gzip
import json
from pathlib import Path
import pickle
import sys

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.lidar_capture import collector_lidar_spec
from feedback_pipeline.openloop_lidar_calibration import (lidar_mount, mini_lidar_to_ego,
    mini_world_to_lidar, predicted_mini_world_to_lidar)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--infos', type=Path, required=True, help='trusted pickle')
    p.add_argument('--data-root', type=Path, required=True)
    p.add_argument('--count', type=int, default=20)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    with args.infos.open('rb') as stream:
        infos = pickle.load(stream)
    if not 1 <= args.count <= len(infos):
        raise ValueError('invalid sample count')
    spec = collector_lidar_spec()
    rows = []
    for i, info in enumerate(infos[:args.count]):
        path = args.data_root / info['folder'] / 'anno' / '{:05d}.json.gz'.format(info['frame_idx'])
        with gzip.open(path, 'rt') as stream:
            anno = json.load(stream)
        sensor = anno['sensors']['LIDAR_TOP']
        ego = next(a for a in anno['bounding_boxes'] if a['class'] == 'ego_vehicle')
        location = dict(zip(('x', 'y', 'z'), ego['location']))
        rotation = dict(zip(('pitch', 'roll', 'yaw'), ego['rotation']))
        expected = info['sensors']['LIDAR_TOP']
        measured = mini_world_to_lidar(sensor['world2lidar'])
        predicted = predicted_mini_world_to_lidar(spec, location, rotation)
        rows.append({'sample': i, 'frame': info['frame_idx'],
            'mount_vs_raw_max_abs': float(np.max(np.abs(lidar_mount(spec) - sensor['lidar2ego']))),
            'lidar2ego_vs_info_max_abs': float(np.max(np.abs(mini_lidar_to_ego(spec) - expected['lidar2ego']))),
            'measured_world2lidar_vs_info_max_abs': float(np.max(np.abs(measured - expected['world2lidar']))),
            'predicted_world2lidar_vs_info_max_abs': float(np.max(np.abs(predicted - expected['world2lidar'])))})
    keys = [k for k in rows[0] if k.endswith('_max_abs')]
    report = {'scope': 'mini annotation calibration comparisons, no event or sensor-time validation',
              'training_ready': False, 'samples': rows,
              'maxima': {k: max(r[k] for r in rows) for k in keys},
              'limitations': ['trusted pickle input', 'derived mount is configuration-based',
                  'predicted world-to-lidar uses ego pose and assumes a rigid mount',
                  'matrix-element errors mix rotation and translation',
                  'does not validate LiDAR timing, model inputs or checkpoint reconstruction']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'samples': len(rows), 'maxima': report['maxima']}))


if __name__ == '__main__':
    main()
