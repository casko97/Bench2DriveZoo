#!/usr/bin/env python3
"""Merge adjacent verified source LiDAR sweeps for diagnostic inspection."""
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
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore


def sha(data):
    return hashlib.sha256(data).hexdigest()


def ego_pose(world):
    if world['frame'] != world['end_frame'] or world['failures']:
        raise ValueError('world observation incomplete')
    actors = [a for a in world['actors'] if a['id'] == world['ego_id']]
    if len(actors) != 1:
        raise ValueError('ego absent or ambiguous')
    transform = actors[0]['transform']
    return carla_transform_matrix(dict(zip(('x', 'y', 'z'), transform['location'])),
                                  dict(zip(('pitch', 'yaw', 'roll'), transform['rotation'])))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ('source-manifest', 'source-bundle', 'source-trace', 'feedback-data', 'output-dir'):
        p.add_argument('--' + arg, required=True, type=Path)
    args = p.parse_args()
    manifest_raw, bundle_raw = args.source_manifest.read_bytes(), args.source_bundle.read_bytes()
    manifest, bundle = json.loads(manifest_raw), json.loads(bundle_raw)
    digest = sha(args.source_trace.read_bytes())
    if (manifest.get('schema') != 'feedback-source-event-10hz-diagnostic-v1' or
            manifest.get('training_ready') is not False or manifest.get('source_bundle_sha256') != sha(bundle_raw) or
            manifest.get('trace_sha256') != digest or bundle.get('trace_sha256') != digest):
        raise ValueError('source manifest, bundle or trace mismatch')
    records, frames, settings = read_trace(args.source_trace)
    if sha(args.source_trace.read_bytes()) != digest or abs(settings.get('fixed_delta_seconds', 0) - .05) > 1e-8:
        raise ValueError('trace changed or timestep differs')
    worlds = {r['frame']: r for r in frames}
    observations = {r['frame']: r for r in records if r.get('kind') == 'observation'}
    if len(observations) != sum(r.get('kind') == 'observation' for r in records):
        raise ValueError('duplicate observation frame')
    samples = manifest['samples']
    if len(samples) != 41 or any(b['source_frame'] != a['source_frame'] + 2 for a, b in zip(samples, samples[1:])):
        raise ValueError('expected 41 consecutive 10 Hz samples')
    with ReadOnlyFeedbackStore(args.feedback_data) as store:
        window = store.get(manifest['window_id'], verify_artifacts=False)
        anchor = store.get(manifest['anchor_id'], verify_artifacts=False)
        trigger = store.get(anchor.trigger_id, verify_artifacts=False)
        run = store.get(trigger.run_id, verify_artifacts=False)
        training = store.get(run.round_id, verify_artifacts=False)
        if window.status != 'complete' or window.trigger_id != trigger.id or run.id != bundle['run_id']:
            raise ValueError('source window or run mismatch')
        sensors = [s for s in training.configuration['sensors'] if s.get('id') == 'LIDAR_TOP']
        if len(sensors) != 1 or sensors[0].get('rotation_frequency') != 10:
            raise ValueError('expected 10 Hz rotating LiDAR')
        mount = lidar_mount(sensors[0])
        window_ids = set(window.frame_ids)
        args.output_dir.mkdir(parents=True, exist_ok=False)
        results = []
        for sample in samples:
            number = sample['source_frame']
            clouds, poses = [], []
            for n in (number - 1, number):
                frame_id = '{}:{}'.format(run.id, n)
                if frame_id not in window_ids:
                    raise ValueError('previous or current sweep not retained')
                frame = store.get(frame_id, verify_artifacts=False)
                data = store.read_artifact(frame.artifacts['LIDAR_TOP'])
                cloud = decode_lidar_points(data)
                obs = observations[n]['sensors']['LIDAR_TOP']
                if (frame.metadata['sensor_frames'].get('LIDAR_TOP') != n or obs['frame'] != n or
                        sha(cloud.tobytes()) != obs['sha256'] or list(cloud.shape) != obs['shape'] or
                        str(cloud.dtype) != obs['dtype']):
                    raise ValueError('source LiDAR/trace mismatch')
                clouds.append(cloud)
                poses.append(ego_pose(worlds[n]))
            if abs(worlds[number]['elapsed_seconds'] - worlds[number - 1]['elapsed_seconds'] - .05) > 1e-5:
                raise ValueError('sweeps are not consecutive in simulation time')
            merged = merge_to_current_ego(clouds[0], clouds[1], poses[0], poses[1], mount)
            encoded = encode_lidar_points(merged)
            filename = '{:08d}_source.npy'.format(number)
            (args.output_dir / filename).write_bytes(encoded)
            azimuth = np.degrees(np.arctan2(merged[:, 1] - mount[1, 3], merged[:, 0] - mount[0, 3]))
            bins, _ = np.histogram(azimuth, bins=np.linspace(-180., 180., 13))
            rel = np.linalg.solve(poses[1], poses[0])
            results.append({'source_frame': number, 'relative_time_seconds': sample['relative_time_seconds'],
                            'file': filename, 'sha256': sha(encoded), 'points': len(merged),
                            'previous_points': len(clouds[0]), 'current_points': len(clouds[1]),
                            'azimuth_bin_counts_30_degrees': bins.tolist(),
                            'ego_translation_m': float(np.linalg.norm(rel[:3, 3])),
                            'ego_rotation_degrees': math.degrees(math.acos(float(np.clip((np.trace(rel[:3, :3])-1)/2, -1, 1))))})
    report = {'schema': 'feedback-source-merged-lidar-diagnostic-v1', 'training_ready': False,
              'source_manifest_sha256': sha(manifest_raw), 'source_trace_sha256': digest, 'samples': results,
              'coordinate_system': 'current CARLA ego XYZ with original intensity',
              'limitations': ['sequential half-sweeps are not a simultaneous scan',
                              'sampled ego transforms are not verified per-ray cast-time poses',
                              'moving actors are not motion-compensated',
                              'not a minisplit-compatible or accepted training dataset']}
    (args.output_dir / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print(json.dumps({'samples': len(results), 'training_ready': False}))


if __name__ == '__main__':
    main()
