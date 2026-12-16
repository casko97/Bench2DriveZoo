#!/usr/bin/env python3
"""Audit callback header timing and camera pose for a recorded VAD event."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_common_start import CAMERAS
from feedback_pipeline.vad_observation_replay import read_window
from feedback_pipeline.openloop_camera_calibration import carla_transform_matrix
from scripts.audit_partial_pair_camera_pose_timing import pose_error


def matrix(pose):
    return carla_transform_matrix(pose['location'], pose['rotation_degrees'])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ('bundle', 'trace', 'feedback-data', 'output'):
        p.add_argument('--' + arg, required=True, type=Path)
    p.add_argument('--all-frames', action='store_true', help='include every 20 Hz frame needed for merged LiDAR')
    args = p.parse_args()
    bundle_raw, trace_raw = args.bundle.read_bytes(), args.trace.read_bytes()
    bundle = json.loads(bundle_raw)
    if bundle.get('schema') != 'feedback-benchmark-event-source-v1' or bundle.get('trace_sha256') != hashlib.sha256(trace_raw).hexdigest():
        raise ValueError('bundle and trace differ')
    window = read_window(args.feedback_data, bundle['window_id'])
    if window['run']['id'] != bundle['run_id']:
        raise ValueError('feedback run differs from bundle')
    rows = {r['frame_number']: r for r in window['frames']}
    anchor = bundle['candidate_frame']
    names = tuple(CAMERAS) + ('LIDAR_TOP', 'GPS', 'IMU')
    output = []
    for frame in (range(anchor-21, anchor+61) if args.all_frames else range(anchor-20, anchor+61, 2)):
        source = rows[frame]
        headers = source['policy_context'].get('sensor_header_observations', {})
        poses = source['policy_context'].get('camera_pose_observations', {})
        sensors = {}
        for name in names:
            header = headers.get(name, {'status': 'unavailable'})
            state = {'status': header.get('status'), 'aligned': header.get('aligned'),
                     'timestamp_difference_seconds': header.get('timestamp_difference_seconds')}
            if header.get('status') == 'observed_header':
                if (header.get('frame') != frame or header.get('snapshot_frame') != frame or
                        not math.isfinite(header['timestamp_difference_seconds'])):
                    raise ValueError('malformed or mismatched header frame')
                if name in CAMERAS:
                    pose = poses.get(name, {})
                    if pose.get('status') == 'observed_snapshot' and pose.get('snapshot_frame') == frame:
                        state['header_vs_snapshot_pose'] = pose_error(matrix(header), matrix(pose))
            sensors[name] = state
        output.append({'frame': frame, 'relative_time_seconds': (frame-anchor)*.05, 'sensors': sensors})
    counts = {name: {'matched': sum(r['sensors'][name].get('aligned') is True for r in output),
                     'mismatched': sum(r['sensors'][name].get('aligned') is False for r in output),
                     'unavailable': sum(r['sensors'][name].get('aligned') is None for r in output)} for name in names}
    pose_errors = [r['sensors'][name]['header_vs_snapshot_pose'] for r in output for name in CAMERAS
                   if 'header_vs_snapshot_pose' in r['sensors'][name]]
    report = {'scope': 'original event callback headers versus world snapshots; diagnostic only',
              'training_ready': False, 'bundle_sha256': hashlib.sha256(bundle_raw).hexdigest(),
              'samples': output, 'counts': counts, 'camera_pose_comparisons': len(pose_errors),
              'max_camera_position_error_m': max((r['position_m'] for r in pose_errors), default=None),
              'max_camera_rotation_error_deg': max((r['rotation_deg'] for r in pose_errors), default=None),
              'limitations': ['matching metadata does not independently establish pixel exposure timing',
                  'camera snapshots and callback observations are not atomic',
                  'this is not full simulator-state or training-data validation']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({k: report[k] for k in ('counts', 'camera_pose_comparisons',
                                             'max_camera_position_error_m', 'max_camera_rotation_error_deg')}))


if __name__ == '__main__':
    main()
