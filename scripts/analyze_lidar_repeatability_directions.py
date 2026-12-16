#!/usr/bin/env python3
"""Analyze spatial and directional differences in saved repeatability sweeps."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree


def load_sweep(root, sample):
    path = root / sample['file']
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != sample['npy_sha256']:
        raise ValueError('sweep file digest mismatch: {}'.format(path))
    points = np.load(path, allow_pickle=False)
    if (points.ndim != 2 or points.shape[1] != 4 or points.dtype != np.float32 or
            not np.isfinite(points).all() or len(points) != sample['points'] or
            hashlib.sha256(points.tobytes()).hexdigest() != sample['raw_sha256']):
        raise ValueError('invalid sweep: {}'.format(path))
    return points


def compare(source, target):
    a = source[:, :3].astype(np.float64)
    b = target[:, :3].astype(np.float64)
    ar, br = np.linalg.norm(a, axis=1), np.linalg.norm(b, axis=1)
    if not len(a) or not len(b) or (ar <= 0).any() or (br <= 0).any():
        raise ValueError('empty sweep or zero-length ray')
    distance = cKDTree(b).query(a, k=1)[0]
    chord, index = cKDTree(b / br[:, None]).query(a / ar[:, None], k=1)
    angle = np.degrees(2 * np.arcsin(np.minimum(chord / 2, 1)))
    unmatched = distance > .1
    close = unmatched & (angle < .01)
    azimuth = np.degrees(np.arctan2(a[:, 1], a[:, 0]))
    bins = []
    for low, high in zip(range(-180, 180, 30), range(-150, 181, 30)):
        mask = (azimuth >= low) & (azimuth < high)
        if mask.any():
            bins.append({'azimuth_degrees': [low, high], 'points': int(mask.sum()),
                         'unmatched': int((mask & unmatched).sum())})
    return {'source_points': len(a), 'target_points': len(b),
            'unmatched_over_10cm': int(unmatched.sum()),
            'fraction_unmatched_with_direction_within_0_01_degree':
                float(np.mean(angle[unmatched] < .01)) if unmatched.any() else None,
            'median_angle_degrees_for_unmatched': float(np.median(angle[unmatched])) if unmatched.any() else None,
            'median_absolute_range_difference_m_for_close_directions':
                float(np.median(np.abs(ar[close] - br[index[close]]))) if close.any() else None,
            'fraction_target_closer_for_close_directions':
                float(np.mean(br[index[close]] < ar[close])) if close.any() else None,
            'unmatched_sensor_z_quantiles_m':
                [float(x) for x in np.quantile(a[unmatched, 2], [.05, .5, .95])] if unmatched.any() else None,
            'azimuth_bins': bins}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--capture', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    report_bytes = (args.capture / 'report.json').read_bytes()
    original = json.loads(report_bytes)
    if original['failure'] is not None:
        raise ValueError('repeatability capture failed')
    conditions = {}
    for label, condition in original['conditions'].items():
        runs = condition['runs']
        if len(runs) != 2 or any(len(run) != original['sample_frames'] for run in runs):
            raise ValueError('incomplete condition {}'.format(label))
        comparisons = []
        for i, (left, right) in enumerate(zip(*runs)):
            result = compare(load_sweep(args.capture, left), load_sweep(args.capture, right))
            result['index'] = i
            comparisons.append(result)
        conditions[label] = comparisons
    report = {'scope': 'fixed-scene sweep comparisons, source-to-target', 'training_ready': False,
              'capture_report_sha256': hashlib.sha256(report_bytes).hexdigest(),
              'conditions': conditions,
              'limitations': ['nearest directions are not verified individual ray correspondences',
                  'rays with no return cannot be compared', 'sensor snapshot pose is not cast-time pose',
                  'the reported ordinary LiDAR horizontal_angle may not expose the simulated scan phase',
                  'hit geometry is not identified', 'no benchmark or training acceptance']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'output': str(args.output), 'conditions': list(conditions)}))


if __name__ == '__main__':
    main()
