#!/usr/bin/env python3
"""Export a verified, incomplete 10 Hz camera/navigation event-pair manifest.

This is not a Bench2Drive info pickle, accepted reconstruction, or training data.
It references original files and does not copy them.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.diagnostic_lidar_pair import verify_lidar_pair
from feedback_pipeline.openloop_camera_calibration import (camera_calibration, carla_transform_matrix,
                                                            predicted_world_transforms, snapshot_world_to_camera)
from feedback_pipeline.vad_observation_replay import CAMERAS, read_image, read_window


def sha(data):
    return hashlib.sha256(data).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ('source-bundle', 'source-trace', 'target-trace', 'feedback-data', 'capture', 'output'):
        parser.add_argument('--' + arg, required=True, type=Path)
    parser.add_argument('--diagnostic-boundary-source-frame', type=int,
                        help='explicitly export a different experimental boundary inside the original window')
    args = parser.parse_args()
    bundle = json.loads(args.source_bundle.read_text())
    source_digest = sha(args.source_trace.read_bytes())
    if source_digest != bundle['trace_sha256']:
        raise ValueError('source bundle trace mismatch')
    source, _, source_settings = read_trace(args.source_trace)
    target, target_frames, settings = read_trace(args.target_trace)
    if settings.get('control_replay_source_sha256') != source_digest:
        raise ValueError('target source trace mismatch')
    if any(abs(s.get('fixed_delta_seconds', 0.) - .05) > 1e-8 for s in (source_settings, settings)):
        raise ValueError('10 Hz selection requires 20 Hz fixed-delta traces')
    window = read_window(args.feedback_data, bundle['window_id'])
    original = {f['frame_number']: f for f in window['frames']}
    specs = {v['id']: v for v in window['training_round']['configuration']['sensors']}
    calibration = {name: camera_calibration(specs[name]) for name in CAMERAS}
    summary = json.loads((args.capture / 'summary.json').read_text())
    rows = [json.loads(v) for v in (args.capture / 'frames.jsonl').read_text().splitlines()]
    boundary = (bundle['candidate_frame'] if args.diagnostic_boundary_source_frame is None
                else args.diagnostic_boundary_source_frame)
    has_lidar = summary.get('includes_lidar', False)
    if type(has_lidar) is not bool:
        raise ValueError('invalid LiDAR capture flag')
    starts = [r for r in target if r['kind'] == 'diagnostic_pdm_start']
    if (summary.get('status') != 'complete' or summary.get('training_ready') is not False or
            summary.get('boundary_source_frame') != boundary or len(rows) != summary['frames'] or
            len(starts) != 1 or starts[0].get('source_frame') != boundary or
            [r['source_frame'] for r in rows] != list(range(summary['first_source_frame'], summary['last_source_frame']+1))):
        raise ValueError('invalid diagnostic capture')
    source_observations = {r['frame']: r for r in source if r['kind'] == 'observation'}
    source_commands = {r['frame']: r for r in source if r['kind'] == 'submitted_control'}
    target_observations = {r['frame']: r for r in target if r['kind'] == 'observation'}
    target_commands = {r['frame']: r for r in target if r['kind'] == 'submitted_control'}
    markers = {r['frame']: r for r in target if r['kind'] == 'diagnostic_pdm_video_frame'}
    target_world = {r['frame']: r for r in target_frames}
    def derived_cameras(spec_images, ego_location, ego_rotation, poses, frame_number):
        raw_world2ego = np.linalg.inv(carla_transform_matrix(ego_location, ego_rotation))
        sensors, world2ego = {}, None
        for name in CAMERAS:
            world = predicted_world_transforms(specs[name], raw_world2ego)
            world2ego = world['world2ego']
            pose = poses.get(name, {})
            camera = {'image': spec_images[name], 'cam2ego': calibration[name]['cam2ego'],
                'intrinsic': calibration[name]['intrinsic'], 'predicted_world2cam': world['world2cam'],
                'camera_pose_status': pose.get('status', 'unavailable')}
            if pose.get('status') == 'observed_snapshot':
                if pose.get('sensor_frame') != frame_number or pose.get('snapshot_frame') != frame_number:
                    raise ValueError('camera pose frame mismatch')
                camera['snapshot_world2cam'] = snapshot_world_to_camera(pose['location'], pose['rotation_degrees'])
            sensors[name] = camera
        return sensors, world2ego
    output_rows = []
    from feedback_pipeline.diagnostic_multicamera_capture import diagnostic_sample_rows
    for row in diagnostic_sample_rows(rows, boundary):
        number, target_frame = row['source_frame'], row['target_frame']
        frame, obs, target_obs = original[number], source_observations[number], target_observations[target_frame]
        marker, command = markers[target_frame], target_commands[target_frame]
        if (marker['source_frame'] != number or marker['policy'] != row['policy'] or
                row['training_ready'] is not False or row['wrapper_submitted_command'] != command['submitted_command'] or
                abs(row['simulation_time_seconds'] - target_obs['elapsed_seconds']) > 1e-6 or
                abs(frame['simulation_time_seconds'] - obs['elapsed_seconds']) > 1e-6):
            raise ValueError('target frame marker or control mismatch')
        if any(row['navigation'][name] != target_obs['sensors'][name] for name in ('GPS', 'IMU', 'SPEED')):
            raise ValueError('target navigation mismatch')
        if any(frame['policy_context']['sensor_values'][name] != obs['sensors'][name]
               for name in ('GPS', 'IMU', 'SPEED')):
            raise ValueError('source navigation mismatch')
        if frame['policy_context']['benchmark_submitted_command'] != source_commands[number]['submitted_command']:
            raise ValueError('source submitted control mismatch')
        source_images, target_images = {}, {}
        for name in CAMERAS:
            ref = frame['artifacts'][name]
            image = read_image(args.feedback_data, ref)
            if obs['sensors'][name]['frame'] != number or sha(image.tobytes()) != obs['sensors'][name]['sha256']:
                raise ValueError('source image/trace mismatch')
            source_images[name] = {'path': str((args.feedback_data / 'blobs' / ref['digest']).resolve()),
                                   'sha256': ref['digest'], 'encoding': 'png'}
            item = row['cameras'][name]
            if item['file'] != '{:08d}_{}.png'.format(number, name) or item['sensor_frame'] != target_frame:
                raise ValueError('invalid target camera filename or frame')
            path = args.capture / item['file']
            data = path.read_bytes()
            pixels = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_UNCHANGED)
            if (sha(data) != item['png_sha256'] or pixels is None or list(pixels.shape) != item['shape'] or
                    str(pixels.dtype) != item['dtype'] or sha(pixels.tobytes()) != item['raw_sha256'] or
                    item['raw_sha256'] != target_obs['sensors'][name]['sha256'] or
                    target_obs['sensors'][name]['frame'] != target_frame):
                raise ValueError('target image/trace mismatch')
            target_images[name] = {'path': str(path.resolve()), 'sha256': item['png_sha256'], 'encoding': 'png'}
        source_ego = frame['ego_state']
        source_cameras, source_world2ego = derived_cameras(source_images, source_ego['location'],
            source_ego['rotation_degrees'], frame['policy_context'].get('camera_pose_observations', {}), number)
        target_scene = target_world[target_frame]
        ego = next(a for a in target_scene['actors'] if a['id'] == target_scene['ego_id'])
        loc, rot = ego['transform']['location'], ego['transform']['rotation']
        loc = dict(zip(('x', 'y', 'z'), loc)); rot = dict(zip(('pitch', 'yaw', 'roll'), rot))
        target_cameras, target_world2ego = derived_cameras(target_images, loc, rot,
            row['camera_pose_observations'], target_frame)
        source_lidar, target_lidar = None, None
        if has_lidar:
            if frame['metadata'].get('sensor_frames', {}).get('LIDAR_TOP') != number:
                raise ValueError('source LiDAR is missing or unsynchronized')
            source_lidar, target_lidar = verify_lidar_pair(args.feedback_data, args.capture, number, target_frame,
                frame['artifacts']['LIDAR_TOP'], row['lidar'], obs['sensors']['LIDAR_TOP'],
                target_obs['sensors']['LIDAR_TOP'])
        output_rows.append({'source_frame': number, 'target_frame': target_frame,
            'relative_seconds': round((number-boundary)*0.05, 6),
            'original': {'policy': ('standin_not_vad' if frame['policy_context'].get('planned_trajectories', {}).get('agent') ==
                                    'standin_not_vad' else 'vad'), 'simulation_time_seconds': frame['simulation_time_seconds'],
                         'world2ego_predicted': source_world2ego, 'cameras': source_cameras,
                         'lidar': source_lidar,
                         'navigation': frame['policy_context']['sensor_values'],
                         'submitted_control': frame['policy_context']['benchmark_submitted_command']},
            'diagnostic': {'policy': row['policy'], 'simulation_time_seconds': row['simulation_time_seconds'],
                           'world2ego_predicted': target_world2ego, 'cameras': target_cameras,
                           'lidar': target_lidar,
                           'navigation': row['navigation'], 'submitted_control': row['wrapper_submitted_command']}})
    if (not output_rows or any(b['source_frame'] != a['source_frame']+2 for a, b in zip(output_rows, output_rows[1:])) or
            not any(x['source_frame'] == boundary for x in output_rows)):
        raise ValueError('invalid 10 Hz frame selection or absent handoff')
    report = {'schema': ('feedback-diagnostic-event-pair-v2' if has_lidar or boundary != bundle['candidate_frame']
                         else 'feedback-diagnostic-event-pair-v1'), 'training_ready': False,
        'scope': 'verified 10 Hz camera/navigation and optional LiDAR manifest, incomplete and not a Bench2Drive info file',
        'source_trace_sha256': source_digest, 'target_trace_sha256': sha(args.target_trace.read_bytes()),
        'window_id': bundle['window_id'], 'candidate_frame': bundle['candidate_frame'], 'sample_hz': 10,
        'diagnostic_boundary_source_frame': boundary,
        'experimental_boundary_override': boundary != bundle['candidate_frame'],
        'includes_lidar': has_lidar,
        'frames': output_rows, 'missing_openloop_fields': (['LiDAR calibration and num_points'] if has_lidar else ['LIDAR_TOP and num_points']) + ['ground-truth boxes and class mapping',
            'npc2world', 'near/far route commands and targets', 'dataset history/future targets and masks'],
        'limitations': ['referenced files must remain available', 'source configuration is assumed for replay cameras',
            'camera snapshot pose is not verified renderer capture pose', 'history replay uses recorded source controls',
            'sampled time range ends at the last retained 10 Hz frame; no later terminal image is implied',
            'LiDAR sweep timing and coverage are not validated against minisplit',
            'no common-start or safety acceptance', 'not loader-compatible training data']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'output': str(args.output), 'samples': len(output_rows),
                      'camera_images_verified': len(output_rows)*len(CAMERAS)*2,
                      'lidar_sweeps_verified': len(output_rows)*2 if has_lidar else 0,
                      'training_ready': False}))


if __name__ == '__main__':
    main()
