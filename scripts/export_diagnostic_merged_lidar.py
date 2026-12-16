#!/usr/bin/env python3
"""Create approximate ego-motion-compensated two-sweep diagnostic clouds."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.diagnostic_lidar_pair import verify_lidar_pair
from feedback_pipeline.lidar_capture import decode_lidar_points, encode_lidar_points
from feedback_pipeline.lidar_sweep_merge import merge_to_current_ego
from feedback_pipeline.openloop_camera_calibration import carla_transform_matrix
from feedback_pipeline.openloop_lidar_calibration import lidar_mount
from feedback_pipeline.vad_observation_replay import read_window


def sha(data):
    return hashlib.sha256(data).hexdigest()


def ego_pose(world):
    if world['frame'] != world['end_frame'] or world['failures']:
        raise ValueError('world observation is incomplete')
    ego = [a for a in world['actors'] if a['id'] == world['ego_id']]
    if len(ego) != 1:
        raise ValueError('ego missing or ambiguous')
    t = ego[0]['transform']
    return carla_transform_matrix(dict(zip(('x', 'y', 'z'), t['location'])),
                                  dict(zip(('pitch', 'yaw', 'roll'), t['rotation'])))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ('pair', 'source-trace', 'target-trace', 'feedback-data', 'capture', 'output-dir'):
        p.add_argument('--' + arg, required=True, type=Path)
    args = p.parse_args()
    pair_bytes = args.pair.read_bytes()
    pair = json.loads(pair_bytes)
    if (pair.get('schema') != 'feedback-diagnostic-event-pair-v2' or pair.get('training_ready') is not False or
            pair.get('includes_lidar') is not True or pair['source_trace_sha256'] != sha(args.source_trace.read_bytes()) or
            pair['target_trace_sha256'] != sha(args.target_trace.read_bytes())):
        raise ValueError('invalid pair or trace digest')
    source, source_frames, source_settings = read_trace(args.source_trace)
    target, target_frames, settings = read_trace(args.target_trace)
    if (settings.get('control_replay_source_sha256') != pair['source_trace_sha256'] or
            any(s.get('diagnostic_lidar') is not True or abs(s.get('fixed_delta_seconds', 0) - .05) > 1e-8
                for s in (source_settings, settings))):
        raise ValueError('LiDAR trace provenance or timestep mismatch')
    window = read_window(args.feedback_data, pair['window_id'])
    sensors = [s for s in window['training_round']['configuration']['sensors'] if s.get('id') == 'LIDAR_TOP']
    if len(sensors) != 1 or sensors[0].get('rotation_frequency') != 10:
        raise ValueError('expected a single 10 Hz LiDAR configuration')
    mount = lidar_mount(sensors[0])
    stored = {r['frame_number']: r for r in window['frames']}
    worlds = [{r['frame']: r for r in frames} for frames in (source_frames, target_frames)]
    observations = [{r['frame']: r for r in records if r['kind'] == 'observation'} for records in (source, target)]
    from feedback_pipeline.diagnostic_multicamera_capture import diagnostic_frame_markers
    markers = diagnostic_frame_markers(target, pair['diagnostic_boundary_source_frame'])
    capture_rows = [json.loads(v) for v in (args.capture / 'frames.jsonl').read_text().splitlines()]
    captures = {r['source_frame']: r for r in capture_rows}
    if len(captures) != len(capture_rows):
        raise ValueError('duplicate capture source frame')
    samples = pair['frames']
    if not samples or any(b['source_frame'] != a['source_frame'] + 2 for a, b in zip(samples, samples[1:])):
        raise ValueError('pair does not contain consecutive 10 Hz samples')
    args.output_dir.mkdir(parents=True, exist_ok=False)
    results, omitted = [], []
    for sample in samples:
        sf = sample['source_frame']
        if sf - 1 not in stored or sf - 1 not in captures:
            omitted.append({'source_frame': sf, 'reason': 'preceding source or diagnostic sweep not retained'})
            continue
        clouds, pose_pairs, target_ids = [], [], []
        for n in (sf - 1, sf):
            row, saved = captures[n], stored[n]
            tf = row['target_frame']
            if (markers.get(tf, {}).get('source_frame') != n or saved['metadata']['sensor_frames'].get('LIDAR_TOP') != n):
                raise ValueError('sweep mapping missing or unsynchronized')
            refs = verify_lidar_pair(args.feedback_data, args.capture, n, tf, saved['artifacts']['LIDAR_TOP'],
                row['lidar'], observations[0][n]['sensors']['LIDAR_TOP'], observations[1][tf]['sensors']['LIDAR_TOP'])
            clouds.append([decode_lidar_points(Path(x['path']).read_bytes()) for x in refs])
            pose_pairs.append([ego_pose(worlds[0][n]), ego_pose(worlds[1][tf])])
            target_ids.append(tf)
        if (target_ids[1] != target_ids[0]+1 or
                abs(worlds[0][sf]['elapsed_seconds'] - worlds[0][sf-1]['elapsed_seconds'] - .05) > 1e-5 or
                abs(worlds[1][target_ids[1]]['elapsed_seconds'] - worlds[1][target_ids[0]]['elapsed_seconds'] - .05) > 1e-5):
            raise ValueError('adjacent sweeps are not consecutive in simulation time')
        branches = {}
        for i, label in enumerate(('original', 'diagnostic')):
            merged = merge_to_current_ego(clouds[0][i], clouds[1][i], pose_pairs[0][i], pose_pairs[1][i], mount)
            encoded = encode_lidar_points(merged)
            name = '{:08d}_{}.npy'.format(sf, label)
            (args.output_dir / name).write_bytes(encoded)
            azimuth = np.degrees(np.arctan2(merged[:, 1] - mount[1, 3], merged[:, 0] - mount[0, 3]))
            bins, _ = np.histogram(azimuth, bins=np.linspace(-180., 180., 13))
            rel = np.linalg.solve(pose_pairs[1][i], pose_pairs[0][i])
            angle = math.degrees(math.acos(float(np.clip((np.trace(rel[:3, :3])-1)/2, -1, 1))))
            branches[label] = {'file': name, 'sha256': sha(encoded), 'points': len(merged),
                'previous_points': len(clouds[0][i]), 'current_points': len(clouds[1][i]),
                'azimuth_bin_counts_30_degrees': bins.tolist(),
                'ego_translation_m': float(np.linalg.norm(rel[:3, 3])), 'ego_rotation_degrees': angle}
        results.append({'source_frame': sf, 'target_frame': target_ids[1],
                        'relative_seconds': sample['relative_seconds'], 'branches': branches})
    report = {'schema': 'feedback-diagnostic-merged-lidar-v1', 'training_ready': False,
              'pair_sha256': sha(pair_bytes), 'source_trace_sha256': pair['source_trace_sha256'],
              'target_trace_sha256': pair['target_trace_sha256'], 'samples': results, 'omitted': omitted,
              'coordinate_system': 'current CARLA ego XYZ with original intensity',
              'limitations': ['two sequential sweeps are not a simultaneous 10 Hz capture',
                  'ego transforms are snapshot poses, not verified per-ray or sensor cast-time poses',
                  'moving actors are not motion-compensated and can appear at earlier positions',
                  'source and diagnostic sensors use source configuration by assumption',
                  'complementary angular coverage is not guaranteed by this export',
                  'not a minisplit-compatible or accepted training dataset']}
    (args.output_dir / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print(json.dumps({'samples': len(results), 'omitted': omitted, 'training_ready': False}))


if __name__ == '__main__':
    main()
