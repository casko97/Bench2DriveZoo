#!/usr/bin/env python3
"""Merge paired real-event LiDAR half-sweeps in each rollout's current ego frame."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.lidar_capture import decode_lidar_points, encode_lidar_points
from feedback_pipeline.lidar_sweep_merge import merge_to_current_ego
from feedback_pipeline.openloop_camera_calibration import carla_transform_matrix
from feedback_pipeline.openloop_lidar_calibration import lidar_mount
from feedback_pipeline.vad_observation_replay import read_window


def sha(data):
    return hashlib.sha256(data).hexdigest()


def pose(location, rotation):
    return carla_transform_matrix(dict(zip(('x', 'y', 'z'), location)),
                                  dict(zip(('pitch', 'yaw', 'roll'), rotation)))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ('pair', 'source-manifest', 'source-trace', 'probe', 'sensor-manifest', 'output-dir'):
        p.add_argument('--' + arg, required=True, type=Path)
    args = p.parse_args()
    pair_raw, probe_raw, sensor_raw = args.pair.read_bytes(), args.probe.read_bytes(), args.sensor_manifest.read_bytes()
    pair, probe, sensors = json.loads(pair_raw), json.loads(probe_raw), json.loads(sensor_raw)
    original_manifest = json.loads(args.source_manifest.read_text())
    records, source_frames, settings = read_trace(args.source_trace)
    if (pair.get('schema') != 'feedback-partial-reconstruction-pair-v1' or pair.get('training_ready') is not False or
            pair.get('source_trace_sha256') != sha(args.source_trace.read_bytes()) or
            pair.get('source_manifest_sha256') != sha(args.source_manifest.read_bytes()) or
            pair.get('probe_sha256') != sha(probe_raw) or pair.get('sensor_manifest_sha256') != sha(sensor_raw) or
            probe.get('status') != 'completed' or sensors.get('status') != 'complete' or
            settings.get('fixed_delta_seconds') != .05):
        raise ValueError('incompatible pair, trace or sensor provenance')
    window = read_window(original_manifest['feedback_data'], original_manifest['window_id'])
    specs = [s for s in window['training_round']['configuration']['sensors'] if s.get('id') == 'LIDAR_TOP']
    if len(specs) != 1 or specs[0] != sensors['lidar_spec'] or specs[0].get('rotation_frequency') != 10:
        raise ValueError('source and reconstructed LiDAR configurations differ')
    mount = lidar_mount(specs[0])
    worlds = {r['frame']: r for r in source_frames}
    observations = {r['frame']: r for r in records if r['kind'] == 'observation'}
    target_frames = {r['target_frame']: r for r in probe['background_follow_frames']}
    sensor_rows = {r['target_frame']: r for r in sensors['frames']}
    if len(sensor_rows) != len(sensors['frames']):
        raise ValueError('duplicate sensor frame')
    samples = pair['samples']
    if len(samples) != 41 or any(b['original_source_frame'] != a['original_source_frame']+2 for a, b in zip(samples, samples[1:])):
        raise ValueError('expected 41 consecutive 10 Hz samples')
    args.output_dir.mkdir(parents=True, exist_ok=False)
    results = []
    for sample in samples:
        source_frame = sample['original_source_frame']
        source_refs = sample['original']['lidar_half_sweeps']
        target_refs = sample['reconstructed']['lidar_half_sweeps']
        if ([r['source_frame'] for r in source_refs] != [source_frame-1, source_frame] or
                len(target_refs) != 2 or target_refs[1]['target_frame'] != sample['target_frame'] or
                target_refs[0]['target_frame'] + 1 != target_refs[1]['target_frame']):
            raise ValueError('invalid half-sweep frame mapping')
        data, ego_poses, sensor_pose_errors = {'original': [], 'reconstructed': []}, {'original': [], 'reconstructed': []}, []
        for src, dst in zip(source_refs, target_refs):
            source_world = worlds[src['source_frame']]
            target_world = target_frames[dst['target_frame']]
            sensor_row = sensor_rows[dst['target_frame']]
            if (source_world.get('end_frame') != source_world['frame'] or source_world.get('failures') or
                    sensor_row['original_source_frame'] != src['source_frame'] or
                    sensor_row['source_replay_frame'] != target_world['source_observed_frame'] or
                    sensor_row['lidar']['target_frame'] != dst['target_frame']):
                raise ValueError('sweep and world observation do not align')
            src_raw, dst_raw = Path(src['path']).read_bytes(), Path(dst['path']).read_bytes()
            a, b = decode_lidar_points(src_raw), decode_lidar_points(dst_raw)
            if (sha(src_raw) != src['sha256'] or sha(dst_raw) != dst['sha256'] or
                    sha(a.tobytes()) != observations[src['source_frame']]['sensors']['LIDAR_TOP']['sha256'] or
                    sha(b.tobytes()) != sensor_row['lidar']['raw_sha256'] or
                    dst['sha256'] != sensor_row['lidar']['file_sha256']):
                raise ValueError('LiDAR data differs from its capture evidence')
            ego = [a for a in source_world['actors'] if a['id'] == source_world['ego_id']]
            if len(ego) != 1:
                raise ValueError('source ego ambiguous')
            transform, target = ego[0]['transform'], target_world['target_ego']
            source_pose = pose(transform['location'], transform['rotation'])
            target_pose = pose(target['location'], target['rotation'])
            data['original'].append(a)
            data['reconstructed'].append(b)
            ego_poses['original'].append(source_pose)
            ego_poses['reconstructed'].append(target_pose)
            actual = sensor_row['lidar']
            observed_sensor = pose(actual['location'], actual['rotation'])
            sensor_pose_errors.append(float(np.linalg.norm((target_pose @ mount)[:3, 3] - observed_sensor[:3, 3])))
        before, now = source_refs[0]['source_frame'], source_refs[1]['source_frame']
        if (abs(worlds[now]['elapsed_seconds'] - worlds[before]['elapsed_seconds'] - .05) > 1e-5 or
                abs(sensor_rows[target_refs[1]['target_frame']]['lidar']['timestamp'] -
                    sensor_rows[target_refs[0]['target_frame']]['lidar']['timestamp'] - .05) > 1e-5):
            raise ValueError('LiDAR half-sweeps are not consecutive in simulation time')
        branches = {}
        for name in ('original', 'reconstructed'):
            merged = merge_to_current_ego(*data[name], *ego_poses[name], mount)
            encoded = encode_lidar_points(merged)
            filename = '{:08d}_{}.npy'.format(source_frame, name)
            (args.output_dir / filename).write_bytes(encoded)
            azimuth = np.degrees(np.arctan2(merged[:, 1] - mount[1, 3], merged[:, 0] - mount[0, 3]))
            bins, _ = np.histogram(azimuth, bins=np.linspace(-180., 180., 13))
            motion = np.linalg.solve(ego_poses[name][1], ego_poses[name][0])
            branches[name] = {'file': filename, 'sha256': sha(encoded), 'points': len(merged),
                              'half_sweep_points': [len(x) for x in data[name]],
                              'azimuth_bin_counts_30_degrees': bins.tolist(),
                              'ego_translation_m': float(np.linalg.norm(motion[:3, 3]))}
        results.append({'original_source_frame': source_frame, 'target_frame': sample['target_frame'],
                        'relative_time_seconds': sample['relative_time_seconds'], 'branches': branches,
                        'target_sensor_position_error_m': sensor_pose_errors})
    report = {'schema': 'feedback-partial-pair-merged-lidar-v1', 'training_ready': False,
              'pair_sha256': sha(pair_raw), 'samples': results,
              'coordinate_system': 'current CARLA ego XYZ with original intensity',
              'limitations': ['successive half-sweeps are not simultaneous',
                  'snapshot ego poses do not establish per-ray cast-time poses',
                  'moving actors are not motion-compensated',
                  'partial scenario reconstruction and training representation are not validated']}
    (args.output_dir / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print(json.dumps({'samples': len(results), 'training_ready': False,
                      'max_sensor_position_error_m': max(max(r['target_sensor_position_error_m']) for r in results)}))


if __name__ == '__main__':
    main()
