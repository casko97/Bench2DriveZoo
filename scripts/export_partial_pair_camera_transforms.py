#!/usr/bin/env python3
"""Derive per-frame mini-convention camera matrices for a diagnostic pair."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_common_start import CAMERAS
from feedback_pipeline.openloop_camera_calibration import (camera_calibration, carla_transform_matrix,
    predicted_world_transforms, snapshot_world_to_camera)


def sha(data):
    return hashlib.sha256(data).hexdigest()


def convert_pose(values, names):
    if isinstance(values, dict):
        return {key: values[key] for key in names}
    if not isinstance(values, list) or len(values) != len(names):
        raise ValueError('invalid pose')
    return dict(zip(names, values))


def matrices(spec, ego, camera):
    ego_location = convert_pose(ego['location'], ('x', 'y', 'z'))
    ego_rotation = convert_pose(ego.get('rotation_degrees', ego.get('rotation')), ('pitch', 'yaw', 'roll'))
    camera_location = convert_pose(camera['location'], ('x', 'y', 'z'))
    camera_rotation = convert_pose(camera.get('rotation_degrees', camera.get('rotation')), ('pitch', 'yaw', 'roll'))
    world2ego = np.linalg.inv(carla_transform_matrix(ego_location, ego_rotation))
    predicted = predicted_world_transforms(spec, world2ego)
    observed = snapshot_world_to_camera(camera_location, camera_rotation)
    return {'world2cam': observed, 'predicted_world2cam': predicted['world2cam'],
            'world2ego': predicted['world2ego'],
            'max_abs_world2cam_matrix_difference': float(np.max(np.abs(
                np.asarray(observed) - np.asarray(predicted['world2cam']))))}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--pair', required=True, type=Path)
    p.add_argument('--sensor-manifest', required=True, type=Path)
    p.add_argument('--output', required=True, type=Path)
    args = p.parse_args()
    pair_raw, sensor_raw = args.pair.read_bytes(), args.sensor_manifest.read_bytes()
    pair, sensors = json.loads(pair_raw), json.loads(sensor_raw)
    if (pair.get('schema') != 'feedback-partial-reconstruction-pair-merged-v1' or
            pair.get('training_ready') is not False or pair.get('sensor_manifest_sha256') != sha(sensor_raw) or
            sensors.get('status') != 'complete' or sensors.get('candidate_original_frame') != pair.get('candidate_source_frame')):
        raise ValueError('incompatible pair and camera capture')
    specs = {s['id']: s for s in sensors['camera_specs']}
    if len(specs) != 6 or set(specs) != set(CAMERAS) or len(pair['samples']) != 41:
        raise ValueError('incomplete camera specifications or samples')
    for name in CAMERAS:
        calibration = camera_calibration(specs[name])
        for key in ('cam2ego', 'intrinsic'):
            if not np.allclose(calibration[key], pair['camera_calibration'][name][key], atol=1e-10, rtol=0):
                raise ValueError('camera calibration differs from paired capture')
    sensor_rows = {row['target_frame']: row for row in sensors['frames']}
    if len(sensor_rows) != len(sensors['frames']):
        raise ValueError('duplicate sensor frames')
    rows = []
    for sample in pair['samples']:
        frame, target_frame = sample['original_source_frame'], sample['target_frame']
        result = {'original_source_frame': frame, 'target_frame': target_frame,
                  'relative_time_seconds': sample['relative_time_seconds']}
        for branch in ('original', 'reconstructed'):
            data = sample[branch]
            result[branch] = {}
            for name in CAMERAS:
                if branch == 'original':
                    camera = data['policy_context']['camera_pose_observations'][name]
                    if (camera.get('status') != 'observed_snapshot' or camera.get('sensor_frame') != frame or
                            camera.get('snapshot_frame') != frame):
                        raise ValueError('source camera snapshot is unavailable or misaligned')
                else:
                    camera = data['cameras'][name]['sensor_pose']
                values = matrices(specs[name], data['ego_state'], camera)
                if branch == 'original':
                    values['timestamp_alignment'] = 'unavailable'
                else:
                    sensor_row = sensor_rows[target_frame]
                    measurement = sensor_row['cameras'][name]
                    if measurement['file_sha256'] != data['cameras'][name]['sha256']:
                        raise ValueError('paired camera differs from sensor manifest')
                    reference = (sensor_row['lidar']['timestamp'] if 'lidar' in sensor_row else
                                 sensor_row['navigation']['IMU']['timestamp'])
                    difference = measurement['timestamp'] - reference
                    values['timestamp_difference_seconds'] = difference
                    values['timestamp_alignment'] = 'matched' if abs(difference) <= 1e-5 else 'mismatch'
                values.update(data_path=data['cameras'][name]['path'], image_sha256=data['cameras'][name]['sha256'],
                              cam2ego=pair['camera_calibration'][name]['cam2ego'],
                              intrinsic=pair['camera_calibration'][name]['intrinsic'])
                result[branch][name] = values
        rows.append(result)
    report = {'schema': 'feedback-partial-pair-camera-transforms-v1', 'training_ready': False,
              'scope': 'per-frame camera matrices from saved sensor poses; diagnostic only',
              'pair_sha256': sha(pair_raw), 'sensor_manifest_sha256': sha(sensor_raw), 'samples': rows,
              'limitations': ['source camera pose is a same-frame actor snapshot, not independently verified render-time pose',
                  'target pose is supplied with the camera measurement, not an independent renderer timing proof',
                  'rigid-mount prediction is a comparison, not ground truth or acceptance',
                  'complete annotations, navigation and scenario reconstruction remain unvalidated']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'samples': len(rows), 'camera_poses': len(rows)*12,
        'max_abs_world2cam_matrix_difference': {b: max(c['max_abs_world2cam_matrix_difference']
            for r in rows for c in r[b].values()) for b in ('original', 'reconstructed')},
        'target_camera_timestamp_mismatches': sum(c['timestamp_alignment'] == 'mismatch'
            for r in rows for c in r['reconstructed'].values()), 'training_ready': False}))


if __name__ == '__main__':
    main()
