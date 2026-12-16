#!/usr/bin/env python3
"""Summarize saved mini LiDAR point counts and angular return coverage."""
import argparse
import json
from pathlib import Path
import pickle

import laspy
import numpy as np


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
    rows = []
    for i, info in enumerate(infos[:args.count]):
        filename = args.data_root / info['folder'] / 'lidar' / '{:05d}.laz'.format(info['frame_idx'])
        cloud = laspy.read(filename)
        x, y = np.asarray(cloud.x), np.asarray(cloud.y)
        # The collector writes points in CARLA ego axes and uses a fixed mount.
        angle = np.degrees(np.arctan2(y, x + .39))
        counts, _ = np.histogram(angle, bins=np.linspace(-180., 180., 13))
        rows.append({'sample': i, 'frame': info['frame_idx'], 'points': len(x),
                     'azimuth_bin_counts_30_degrees': counts.tolist()})
    result = {'scope': 'saved mini LAZ returns in 30-degree ego-azimuth bins', 'training_ready': False,
              'samples': rows, 'min_points': min(x['points'] for x in rows),
              'max_points': max(x['points'] for x in rows),
              'min_bin_count': min(min(x['azimuth_bin_counts_30_degrees']) for x in rows),
              'limitations': ['one route segment, not a representative dataset-wide comparison',
                  'return coverage does not prove individual ray directions or acquisition timing',
                  'fixed collector mount is assumed', 'trusted pickle input',
                  'point counts depend on the scene; no equivalence threshold is established']}
    with args.output.open('x') as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({k: result[k] for k in ('min_points', 'max_points', 'min_bin_count')}))


if __name__ == '__main__':
    main()
