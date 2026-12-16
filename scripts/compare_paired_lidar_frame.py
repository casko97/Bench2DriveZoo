#!/usr/bin/env python3
"""Compare a paired diagnostic LiDAR frame in sensor coordinates."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.lidar_capture import decode_lidar_points


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ('pair', 'source-trace', 'target-trace', 'output'):
        p.add_argument('--' + arg, required=True, type=Path)
    p.add_argument('--source-frame', type=int, required=True)
    args = p.parse_args()
    sha = lambda data: hashlib.sha256(data).hexdigest()
    pair = json.loads(args.pair.read_text())
    source_digest = sha(args.source_trace.read_bytes())
    if (pair.get('schema') != 'feedback-diagnostic-event-pair-v2' or pair.get('training_ready') is not False or
            pair.get('includes_lidar') is not True or pair.get('source_trace_sha256') != source_digest or
            pair.get('target_trace_sha256') != sha(args.target_trace.read_bytes())):
        raise ValueError('pair or trace digest mismatch')
    source, _, _ = read_trace(args.source_trace)
    target, _, settings = read_trace(args.target_trace)
    if settings.get('control_replay_source_sha256') != source_digest:
        raise ValueError('target source mismatch')
    samples = [s for s in pair['frames'] if s['source_frame'] == args.source_frame]
    if len(samples) != 1:
        raise ValueError('paired source frame missing or ambiguous')
    sample = samples[0]
    sf, tf = sample['source_frame'], sample['target_frame']
    markers = [r for r in target if r['kind'] == 'diagnostic_pdm_video_frame' and r['frame'] == tf and r['source_frame'] == sf]
    if len(markers) != 1:
        raise ValueError('diagnostic frame mapping missing or ambiguous')
    arrays = []
    for branch, records, frame in (('original', source, sf), ('diagnostic', target, tf)):
        obs = [r for r in records if r['kind'] == 'observation' and r['frame'] == frame]
        if len(obs) != 1:
            raise ValueError('LiDAR observation missing or ambiguous')
        ref = sample[branch]['lidar']
        data = Path(ref['path']).read_bytes()
        if sha(data) != ref['sha256']:
            raise ValueError('LiDAR file digest mismatch')
        points = decode_lidar_points(data)
        sensor = obs[0]['sensors']['LIDAR_TOP']
        if (sensor['frame'] != frame or sensor['sha256'] != sha(points.tobytes()) or
                sensor['shape'] != list(points.shape) or sensor['dtype'] != str(points.dtype) or not len(points)):
            raise ValueError('LiDAR trace observation differs')
        arrays.append(points)
    def metrics(a, b):
        distance = cKDTree(b[:, :3]).query(a[:, :3])[0]
        return {'fraction_within_1cm': float(np.mean(distance <= .01)),
                'fraction_over_10cm': float(np.mean(distance > .1)),
                'median_m': float(np.median(distance)), 'p95_m': float(np.quantile(distance, .95)),
                'max_m': float(np.max(distance))}
    a, b = arrays
    result = {'scope': 'one synchronized paired LiDAR frame, nearest XYZ in sensor coordinates',
              'training_ready': False, 'source_frame': sf, 'target_frame': tf,
              'original_points': len(a), 'diagnostic_points': len(b),
              'ordered_raw_equal': a.tobytes() == b.tobytes(),
              'original_to_diagnostic': metrics(a, b), 'diagnostic_to_original': metrics(b, a),
              'limitations': ['nearest points are not individual ray correspondences',
                  'intensity differences, cast-time pose and underlying geometry are not evaluated',
                  'one frame and one event do not establish reconstruction or model-input equivalence']}
    with args.output.open('x') as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps(result))


if __name__ == '__main__':
    main()
