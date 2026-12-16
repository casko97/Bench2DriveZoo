#!/usr/bin/env python3
"""Measure paired merged-cloud alignment at selected similar-ego frames."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.lidar_capture import decode_lidar_points


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--pair', required=True, type=Path)
    p.add_argument('--output', required=True, type=Path)
    p.add_argument('--offsets', nargs='+', type=int, default=[-20, -10, 0],
                   help='20 Hz source-frame offsets relative to the anchor')
    args = p.parse_args()
    raw = args.pair.read_bytes()
    pair = json.loads(raw)
    if pair.get('schema') != 'feedback-partial-reconstruction-pair-merged-v1' or pair.get('training_ready') is not False:
        raise ValueError('unsupported paired manifest')
    samples = {r['original_source_frame']: r for r in pair['samples']}
    if len(samples) != len(pair['samples']) or not args.offsets or len(set(args.offsets)) != len(args.offsets):
        raise ValueError('duplicate samples or offsets')
    rows = []
    for offset in args.offsets:
        frame = pair['candidate_source_frame'] + offset
        sample = samples.get(frame)
        if sample is None:
            raise ValueError('requested paired frame is missing')
        original, reconstructed = sample['original']['ego_state'], sample['reconstructed']['ego_state']
        position = [original['location'][k] for k in ('x', 'y', 'z')]
        rotation = [original['rotation_degrees'][k] for k in ('pitch', 'yaw', 'roll')]
        position_error = math.dist(position, reconstructed['location'])
        rotation_error = max(abs((a-b+180) % 360-180) for a, b in zip(rotation, reconstructed['rotation']))
        if position_error > .05 or rotation_error > .5:
            raise ValueError('ego states differ beyond the diagnostic comparison bounds')
        clouds = []
        for branch in ('original', 'reconstructed'):
            ref = sample[branch]['merged_lidar']
            data = Path(ref['path']).read_bytes()
            cloud = decode_lidar_points(data)
            if hashlib.sha256(data).hexdigest() != ref['sha256'] or len(cloud) != ref['points'] or not len(cloud):
                raise ValueError('merged cloud digest or point count mismatch')
            clouds.append(cloud[:, :3])
        metrics = {}
        for name, a, b in (('original_to_reconstructed', clouds[0], clouds[1]),
                           ('reconstructed_to_original', clouds[1], clouds[0])):
            distances = cKDTree(b).query(a, k=1, workers=1)[0]
            metrics[name] = {'median_m': float(np.median(distances)), 'p95_m': float(np.quantile(distances, .95)),
                             'fraction_within_1cm': float(np.mean(distances <= .01)),
                             'fraction_within_10cm': float(np.mean(distances <= .1)),
                             'fraction_within_50cm': float(np.mean(distances <= .5))}
        rows.append({'source_frame': frame, 'relative_time_seconds': sample['relative_time_seconds'],
                     'ego_position_error_m': position_error, 'ego_rotation_error_deg': rotation_error,
                     'points': [len(clouds[0]), len(clouds[1])], 'nearest_neighbor': metrics})
    report = {'scope': 'merged-cloud nearest-neighbor geometry at similar ego poses; diagnostic only',
              'pair_sha256': hashlib.sha256(raw).hexdigest(), 'samples': rows, 'training_ready': False,
              'limitations': ['nearest neighbors are not ray correspondences',
                  'dynamic actors and sensor sampling differences can affect distances',
                  'ego similarity does not validate all nearby actors, scenario state or sensor timing',
                  'no acceptance threshold is established']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'samples': len(rows), 'training_ready': False,
                      'fractions_within_10cm': [r['nearest_neighbor']['original_to_reconstructed']['fraction_within_10cm'] for r in rows]}))


if __name__ == '__main__':
    main()
