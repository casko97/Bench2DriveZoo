#!/usr/bin/env python3
"""Verify source event LiDAR artifacts against their synchronized trace."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.lidar_capture import decode_lidar_points, collector_lidar_spec
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('--feedback-data', type=Path, required=True)
p.add_argument('--anchor', required=True)
p.add_argument('--trace', type=Path, required=True)
p.add_argument('--output', type=Path, required=True)
args = p.parse_args()
records, _, settings = read_trace(args.trace)
if settings.get('diagnostic_lidar') is not True:
    raise ValueError('source trace does not declare LiDAR capture')
observations = {r['frame']: r for r in records if r['kind'] == 'observation'}
if len(observations) != sum(r['kind'] == 'observation' for r in records):
    raise ValueError('duplicate sensor observation')
with ReadOnlyFeedbackStore(args.feedback_data) as store:
    anchor = store.get(args.anchor)
    trigger = store.get(anchor.trigger_id)
    run = store.get(trigger.run_id)
    training = store.get(run.round_id)
    sensors = [s for s in training.configuration['sensors'] if s.get('id') == 'LIDAR_TOP']
    if len(sensors) != 1 or sensors[0] != collector_lidar_spec():
        raise ValueError('recorded LiDAR sensor specification differs')
    matches = [store.get(i) for i in store.list_ids('event_window')]
    matches = [w for w in matches if w.trigger_id == trigger.id]
    if len(matches) != 1 or matches[0].status != 'complete':
        raise ValueError('expected one complete event window')
    window = matches[0]
    frames = [store.get(i) for i in window.frame_ids]
    if not frames or any(b.frame_number != a.frame_number+1 for a, b in zip(frames, frames[1:])):
        raise ValueError('source window frames are not consecutive')
    rows = []
    for frame in frames:
        ref = frame.artifacts['LIDAR_TOP']
        if ref.media_type != 'application/x-npy' or frame.metadata['sensor_frames']['LIDAR_TOP'] != frame.frame_number:
            raise ValueError('LiDAR media type or frame mismatch')
        points = decode_lidar_points(store.read_artifact(ref))
        traced = observations[frame.frame_number]['sensors']['LIDAR_TOP']
        if (traced['frame'] != frame.frame_number or traced['sha256'] != hashlib.sha256(points.tobytes()).hexdigest()
                or traced['shape'] != list(points.shape) or traced['dtype'] != str(points.dtype)):
            raise ValueError('source LiDAR differs from trace')
        rows.append({'frame': frame.frame_number, 'points': len(points), 'artifact_sha256': ref.digest})
report = {'scope': 'source LiDAR artifact, frame and trace integrity only', 'training_ready': False,
          'anchor_id': anchor.id, 'window_id': window.id, 'frames': len(rows), 'sweeps': rows,
          'limitations': ['sensor settings are declared rather than independently queried',
              'capture timing and scan coverage have not been compared with mini LiDAR',
              'no reconstructed counterpart, scenario acceptance or training validation']}
with args.output.open('x') as out:
    json.dump(report, out, indent=2, allow_nan=False)
    out.write('\n')
print(json.dumps({'frames': len(rows), 'output': str(args.output), 'training_ready': False}))
