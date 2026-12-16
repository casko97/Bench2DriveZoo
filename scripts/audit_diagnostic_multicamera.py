#!/usr/bin/env python3
"""Verify every diagnostic camera image against its manifest and replay trace."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import sys
import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.replay_candidate_images import CAMERAS

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--capture', required=True, type=Path)
parser.add_argument('--trace', required=True, type=Path)
parser.add_argument('--output', required=True, type=Path)
args = parser.parse_args()
summary = json.loads((args.capture / 'summary.json').read_text())
rows = [json.loads(line) for line in (args.capture / 'frames.jsonl').read_text().splitlines()]
if (summary.get('schema') != 'feedback-diagnostic-multicamera-v1' or summary.get('status') != 'complete' or
        summary.get('training_ready') is not False or len(rows) != summary['frames'] or
        [r['source_frame'] for r in rows] != list(range(summary['first_source_frame'], summary['last_source_frame'] + 1))):
    raise ValueError('incomplete or invalid diagnostic capture')
records, _, _ = read_trace(args.trace)
observations = {r['frame']: r for r in records if r['kind'] == 'observation'}
commands = {r['frame']: r for r in records if r['kind'] == 'submitted_control'}
from feedback_pipeline.diagnostic_multicamera_capture import diagnostic_frame_markers
markers = diagnostic_frame_markers(records, summary['boundary_source_frame'])
poses = Counter()
lidar_verified = 0
for index, row in enumerate(rows):
    target = row['target_frame']
    if index and target != rows[index-1]['target_frame'] + 1:
        raise ValueError('target frame gap')
    marker, observation, command = markers[target], observations[target], commands[target]
    if (marker['source_frame'] != row['source_frame'] or marker['policy'] != row['policy'] or
            row['training_ready'] is not False or row['wrapper_submitted_command'] != command['submitted_command'] or
            abs(row['simulation_time_seconds'] - observation['elapsed_seconds']) > 1e-6):
        raise ValueError('diagnostic frame does not match replay trace')
    if set(row['cameras']) != set(CAMERAS) or set(row['camera_pose_observations']) != set(CAMERAS):
        raise ValueError('camera or pose set differs')
    for name in ('GPS', 'IMU', 'SPEED'):
        if row['navigation'][name] != observation['sensors'][name]:
            raise ValueError('navigation differs for {}'.format(name))
    for name in CAMERAS:
        item = row['cameras'][name]
        if item['file'] != '{:08d}_{}.png'.format(row['source_frame'], name) or item['sensor_frame'] != target:
            raise ValueError('invalid camera filename or frame')
        data = (args.capture / item['file']).read_bytes()
        if hashlib.sha256(data).hexdigest() != item['png_sha256']:
            raise ValueError('camera PNG digest differs')
        image = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_UNCHANGED)
        if image is None or list(image.shape) != item['shape'] or str(image.dtype) != item['dtype']:
            raise ValueError('camera PNG shape or dtype differs')
        raw = hashlib.sha256(image.tobytes()).hexdigest()
        traced = observation['sensors'][name]
        if (raw != item['raw_sha256'] or raw != traced['sha256'] or traced['frame'] != target or
                traced['shape'] != item['shape'] or traced['dtype'] != item['dtype']):
            raise ValueError('camera raw bytes differ from trace')
        pose = row['camera_pose_observations'][name]
        if pose['snapshot_frame'] != target or pose['sensor_frame'] != target:
            raise ValueError('camera pose and image frame differ')
        poses[(name, pose['status'])] += 1
    if summary.get('includes_lidar', False):
        from feedback_pipeline.lidar_capture import decode_lidar_points
        item = row['lidar']
        if item['file'] != '{:08d}_LIDAR_TOP.npy'.format(row['source_frame']) or item['sensor_frame'] != target:
            raise ValueError('invalid LiDAR filename or frame')
        data = (args.capture / item['file']).read_bytes()
        points = decode_lidar_points(data)
        traced = observation['sensors']['LIDAR_TOP']
        if (hashlib.sha256(data).hexdigest() != item['npy_sha256'] or
                hashlib.sha256(points.tobytes()).hexdigest() != item['raw_sha256'] or
                item['raw_sha256'] != traced['sha256'] or list(points.shape) != item['shape'] or
                item['shape'] != traced['shape'] or item['dtype'] != traced['dtype'] or traced['frame'] != target):
            raise ValueError('LiDAR data differs from manifest or trace')
        lidar_verified += 1
report = {'scope': 'diagnostic image/trace integrity; not capture-time pose, reconstruction or training acceptance',
          'training_ready': False, 'frames': len(rows), 'images_verified': len(rows) * len(CAMERAS),
          'lidar_sweeps_verified': lidar_verified,
          'camera_pose_status_counts': {name: {status: count for (camera, status), count in poses.items() if camera == name}
                                        for name in CAMERAS},
          'limitations': ['camera snapshot poses are not independently validated renderer poses',
                          'camera calibration and full open-loop dataset annotations are not constructed',
                          'PDM route and scenario acceptance remain unresolved']}
with args.output.open('x', encoding='utf-8') as stream:
    json.dump(report, stream, indent=2, allow_nan=False)
    stream.write('\n')
print(json.dumps({'output': str(args.output), 'frames': len(rows), 'images_verified': report['images_verified']}))
