#!/usr/bin/env python3
"""Compare source and reconstructed half-sweep return sectors at every event tick."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.lidar_capture import decode_lidar_points
from feedback_pipeline.vad_observation_replay import read_window


def sha(data):
    return hashlib.sha256(data).hexdigest()


def histogram(points):
    angle = np.degrees(np.arctan2(points[:, 1], points[:, 0]))
    return np.histogram(angle, bins=np.linspace(-180., 180., 13))[0]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ('source-manifest', 'source-trace', 'probe', 'sensors', 'output'):
        p.add_argument('--' + arg, required=True, type=Path)
    args = p.parse_args()
    source = json.loads(args.source_manifest.read_text())
    trace, _, _ = read_trace(args.source_trace)
    probe = json.loads(args.probe.read_text())
    capture_raw = (args.sensors / 'manifest.json').read_bytes()
    capture = json.loads(capture_raw)
    if (source.get('trace_sha256') != sha(args.source_trace.read_bytes()) or probe.get('status') != 'completed' or
            probe.get('event_sensors', {}).get('manifest') != str(args.sensors / 'manifest.json') or
            capture.get('status') != 'complete' or capture.get('candidate_original_frame') != source['candidate_frame']):
        raise ValueError('incompatible source or target capture')
    observations = {r['frame']: r for r in trace if r['kind'] == 'observation'}
    window = read_window(source['feedback_data'], source['window_id'])
    original = {r['frame_number']: r for r in window['frames']}
    frames = capture['frames']
    if len(frames) != 82 or [r['original_source_frame'] for r in frames] != list(range(source['candidate_frame']-21, source['candidate_frame']+61)):
        raise ValueError('incomplete phase comparison interval')
    rows = []
    for sample in frames:
        frame = sample['original_source_frame']
        ref = original[frame]['artifacts']['LIDAR_TOP']
        source_data = (Path(source['feedback_data']) / 'blobs' / ref['digest']).read_bytes()
        target = sample['lidar']
        name = target['file']
        if Path(name).name != name:
            raise ValueError('invalid target file name')
        target_data = (args.sensors / name).read_bytes()
        a, b = decode_lidar_points(source_data), decode_lidar_points(target_data)
        if (sha(source_data) != ref['digest'] or len(source_data) != ref['size'] or
                sha(a.tobytes()) != observations[frame]['sensors']['LIDAR_TOP']['sha256'] or
                sha(target_data) != target['file_sha256'] or sha(b.tobytes()) != target['raw_sha256'] or
                target['target_frame'] != sample['target_frame']):
            raise ValueError('half-sweep integrity or frame mismatch')
        x, y = histogram(a), histogram(b)
        denom = float(np.linalg.norm(x) * np.linalg.norm(y))
        if denom == 0:
            raise ValueError('empty LiDAR sector histogram')
        rows.append({'source_frame': frame, 'target_frame': sample['target_frame'],
                     'relative_time_seconds': (frame-source['candidate_frame'])*.05,
                     'source_bins': x.tolist(), 'target_bins': y.tolist(),
                     'histogram_cosine_similarity': float(np.dot(x, y)/denom)})
    report = {'scope': 'return-sector similarity for every paired half-sweep; diagnostic only',
              'capture_sha256': sha(capture_raw), 'samples': rows,
              'minimum_cosine_similarity': min(r['histogram_cosine_similarity'] for r in rows),
              'samples_below_0_6': sum(r['histogram_cosine_similarity'] < .6 for r in rows),
              'training_ready': False,
              'limitations': ['return-sector histograms do not prove ray-by-ray phase or scene equivalence',
                  'different ego behavior and traffic affect returns after the handoff',
                  'no training acceptance threshold is established']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({key: report[key] for key in ('minimum_cosine_similarity', 'samples_below_0_6', 'training_ready')}))


if __name__ == '__main__':
    main()
