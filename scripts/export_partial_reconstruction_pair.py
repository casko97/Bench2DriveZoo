#!/usr/bin/env python3
"""Export and visualize a verified but incomplete real-event reconstruction pair."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.lidar_capture import decode_lidar_points
from feedback_pipeline.openloop_camera_calibration import camera_calibration
from feedback_pipeline.partial_pair_observations import target_observations
from feedback_pipeline.vad_observation_replay import CAMERAS, read_image, read_window


def sha(data):
    return hashlib.sha256(data).hexdigest()


def target_payload(root, item):
    name = item['file']
    if not isinstance(name, str) or Path(name).name != name:
        raise ValueError('invalid target sensor filename')
    path = root / name
    raw = path.read_bytes()
    if sha(raw) != item['file_sha256']:
        raise ValueError('target sensor file digest mismatch')
    return path, raw


def terminal_without_decision(frame, candidate, target, decisions):
    """Allow only the observed state immediately after the final PDM action."""
    if frame != candidate + 60 or not decisions:
        return False
    last_source = max(decisions)
    last = decisions[last_source]
    return (target['source_replay_frame'] == last_source + 1 and
            target['target_frame'] == last['target_frame'] + 1)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ('source-manifest', 'source-bundle', 'source-trace', 'replay-trace', 'probe', 'sensors', 'output', 'video'):
        p.add_argument('--' + arg, required=True, type=Path)
    args = p.parse_args()
    source = json.loads(args.source_manifest.read_text())
    bundle_raw = args.source_bundle.read_bytes()
    bundle = json.loads(bundle_raw)
    probe = json.loads(args.probe.read_text())
    capture = json.loads((args.sensors / 'manifest.json').read_text())
    _, _, replay_settings = read_trace(args.replay_trace)
    source_records, _, _ = read_trace(args.source_trace)
    source_digest = sha(args.source_trace.read_bytes())
    if (source.get('schema') != 'feedback-source-event-10hz-diagnostic-v1' or
            source.get('source_bundle_sha256') != sha(bundle_raw) or source.get('trace_sha256') != source_digest or
            bundle.get('trace_sha256') != source_digest or replay_settings.get('control_replay_source_sha256') != source_digest or
            probe.get('source_trace_sha256') != sha(args.replay_trace.read_bytes()) or probe.get('status') != 'completed' or
            capture.get('status') != 'complete' or capture.get('lidar_spec') is None or
            source['candidate_frame'] != capture['candidate_original_frame'] or
            probe['camera_capture']['target_frame'] != capture['candidate_target_frame']):
        raise ValueError('event artifacts have inconsistent provenance or incomplete sensors')
    root = Path(source['feedback_data'])
    window = read_window(root, source['window_id'])
    originals = {frame['frame_number']: frame for frame in window['frames']}
    observations = {r['frame']: r for r in source_records if r['kind'] == 'observation'}
    targets = {r['original_source_frame']: r for r in capture['frames']}
    target_states = {r['source_observed_frame']: r for r in probe['background_follow_frames']}
    actor_rows = {r['source_replay_frame']: r for r in probe.get('event_actor_observations', [])}
    has_observations = bool(capture.get('navigation_specs'))
    if has_observations != bool(actor_rows):
        raise ValueError('reconstructed navigation and actor observations must be captured together')
    recorded_release = bool(probe.get('scenario_recorded_controls_scope'))
    decisions = {r['source_frame']: r for r in probe.get('pdm_decisions', [])}
    if recorded_release == bool(decisions):
        raise ValueError('probe must contain exactly one supported continuation mode')
    specs = {s['id']: s for s in capture['camera_specs']}
    source_specs = {s['id']: s for s in window['training_round']['configuration']['sensors'] if s.get('id') in CAMERAS}
    if specs != source_specs:
        raise ValueError('target camera configuration differs from the original')
    if has_observations:
        source_nav = {s['id']: s for s in window['training_round']['configuration']['sensors'] if s.get('id') in ('GPS', 'IMU')}
        if any(capture['navigation_specs'].get(name) != source_nav.get(name) for name in ('GPS', 'IMU')):
            raise ValueError('target navigation configuration differs from the original')
    calibration = {name: camera_calibration(specs[name]) for name in CAMERAS}
    samples = source['samples']
    candidate = source['candidate_frame']
    if [r['source_frame'] for r in samples] != list(range(candidate-20, candidate+61, 2)):
        raise ValueError('source event does not cover the expected 10 Hz interval')
    rows = []
    camera_timing_mismatches = []
    for item in samples:
        frame = item['source_frame']
        target = targets.get(frame)
        if target is None or set(target.get('cameras', {})) != set(CAMERAS):
            raise ValueError('target camera frame missing')
        target_state = target_states.get(target['source_replay_frame'])
        if target_state is None or target_state['target_frame'] != target['target_frame']:
            raise ValueError('target ego state is not aligned with sensors')
        source_cameras, target_cameras = {}, {}
        for name in CAMERAS:
            source_ref = originals[frame]['artifacts'][name]
            image = read_image(root, source_ref)
            if sha(image.tobytes()) != observations[frame]['sensors'][name]['sha256']:
                raise ValueError('source camera pixels differ from the trace')
            source_cameras[name] = {'path': str((root / 'blobs' / source_ref['digest']).resolve()),
                                    'sha256': source_ref['digest']}
            meta = target['cameras'][name]
            delta = meta['timestamp'] - target['lidar']['timestamp']
            if abs(delta) > 1e-5:
                camera_timing_mismatches.append({'original_source_frame': frame, 'camera': name,
                                                  'timestamp_difference_seconds': delta})
            path, data = target_payload(args.sensors, meta)
            decoded = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_UNCHANGED)
            if (decoded is None or list(decoded.shape) != meta['shape'] or str(decoded.dtype) != meta['dtype'] or
                    sha(decoded.tobytes()) != meta['raw_sha256'] or meta['target_frame'] != target['target_frame']):
                raise ValueError('target camera pixels or frame differ from the manifest')
            target_cameras[name] = {'path': str(path.resolve()), 'sha256': meta['file_sha256'],
                                    'sensor_pose': {'location': meta['location'], 'rotation': meta['rotation']}}
        source_lidar, target_lidar = [], []
        for number in (frame-1, frame):
            ref = originals[number]['artifacts']['LIDAR_TOP']
            source_path = root / 'blobs' / ref['digest']
            data = source_path.read_bytes()
            points = decode_lidar_points(data)
            if (sha(data) != ref['digest'] or len(data) != ref['size'] or
                    sha(points.tobytes()) != observations[number]['sensors']['LIDAR_TOP']['sha256']):
                raise ValueError('source LiDAR differs from the recorded trace')
            source_lidar.append({'source_frame': number, 'path': str(source_path.resolve()), 'sha256': ref['digest']})
            target_half = targets[number]
            meta = target_half['lidar']
            path, data = target_payload(args.sensors, meta)
            points = decode_lidar_points(data)
            if sha(points.tobytes()) != meta['raw_sha256'] or meta['target_frame'] != target_half['target_frame']:
                raise ValueError('target LiDAR differs from the sensor manifest')
            target_lidar.append({'target_frame': target_half['target_frame'], 'path': str(path.resolve()),
                                 'sha256': meta['file_sha256'], 'sensor_pose': {'location': meta['location'],
                                                                                'rotation': meta['rotation']}})
        decision = decisions.get(target['source_replay_frame'])
        terminal = (not recorded_release and decision is None and
                    terminal_without_decision(frame, candidate, target, decisions))
        if not recorded_release and frame >= candidate and decision is None and not terminal:
            raise ValueError('PDM control missing at a continuation sample')
        actors = actor_rows.get(target['source_replay_frame'])
        extra = (target_observations(target, actors, target_state['target_ego'], decision,
                                     allow_missing_actors=terminal)
                 if has_observations else {})
        rows.append({'relative_time_seconds': (frame-candidate)*.05, 'original_source_frame': frame,
                     'target_frame': target['target_frame'], 'original': {'cameras': source_cameras,
                         'lidar_half_sweeps': source_lidar, 'ego_state': item['ego_state'],
                         'actor_states': item['actor_states'], 'policy_context': item['policy_context']},
                     'reconstructed': {'policy': 'pdm' if frame >= candidate and not recorded_release else 'recorded_source_control',
                         'cameras': target_cameras, 'lidar_half_sweeps': target_lidar,
                         'ego_state': target_state['target_ego'], 'mapped_actors': target_state['actors'],
                         'pdm_decision': decision, 'terminal_without_decision': terminal, **extra}})
    if args.output.exists() or args.video.exists():
        raise FileExistsError('refusing to overwrite pair output')
    temporary_video = args.video.with_name(args.video.stem + '.partial.mp4')
    if temporary_video.exists():
        raise FileExistsError(temporary_video)
    process = subprocess.Popen(['ffmpeg', '-v', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', '1600x482',
        '-r', '10', '-i', '-', '-an', '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '20',
        '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(temporary_video)], stdin=subprocess.PIPE)
    try:
        for row in rows:
            panels = []
            for label, key in (('Original VAD', 'original'), ('Reconstruction', 'reconstructed')):
                pixels = cv2.imread(row[key]['cameras']['CAM_FRONT']['path'], cv2.IMREAD_COLOR)
                if pixels is None:
                    raise ValueError('front-camera video input could not be decoded')
                panel = np.zeros((482, 800, 3), dtype=np.uint8)
                panel[32:] = cv2.resize(pixels, (800, 450))
                text = '{} | {:+.1f}s'.format(label, row['relative_time_seconds'])
                if key == 'reconstructed':
                    text += ' | ' + row[key]['policy']
                cv2.putText(panel, text, (10, 23), cv2.FONT_HERSHEY_SIMPLEX, .55, (255, 255, 255), 1, cv2.LINE_AA)
                panels.append(panel)
            process.stdin.write(np.concatenate(panels, axis=1).tobytes())
        process.stdin.close()
        if process.wait() != 0:
            raise RuntimeError('video encoder failed')
        os.replace(temporary_video, args.video)
    except BaseException:
        if process.poll() is None:
            process.kill()
            process.wait()
        raise
    report = {'schema': 'feedback-partial-reconstruction-pair-v1', 'training_ready': False,
              'scope': ('real VAD event and partially reconstructed recorded-control continuation; diagnostic only'
                        if recorded_release else 'real VAD event and partially reconstructed PDM continuation; diagnostic only'),
              'source_trace_sha256': source_digest, 'source_manifest_sha256': sha(args.source_manifest.read_bytes()),
              'probe_sha256': sha(args.probe.read_bytes()), 'sensor_manifest_sha256': sha((args.sensors / 'manifest.json').read_bytes()),
              'candidate_source_frame': candidate, 'camera_calibration': calibration,
              'camera_timestamp_check': {'status': 'mismatch' if camera_timing_mismatches else 'matched',
                  'reference': 'lidar', 'tolerance_seconds': 1e-5, 'mismatches': camera_timing_mismatches},
              'has_navigation_and_actor_observations': (has_observations and all(
                  row['reconstructed'].get('actor_states') is not None for row in rows)),
              'terminal_actor_observation_missing': (has_observations and
                  rows[-1]['reconstructed'].get('actor_states') is None), 'samples': rows,
              'video': str(args.video.resolve()),
              'limitations': ['scenario, provider and simulator hidden state are not fully reconstructed',
                  ('target GPS and full actor annotations are not included' if not has_observations else
                   'target speed is snapshot-derived; class, visibility, point counts and temporal annotations are missing'),
                  ('terminal actor state was not captured' if has_observations and
                   rows[-1]['reconstructed'].get('actor_states') is None else 'actor coverage is not complete ground truth'),
                  'LiDAR half-sweeps are not yet merged',
                  'no preference, safety or training acceptance is implied']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'samples': len(rows), 'training_ready': False, 'video': str(args.video)}))


if __name__ == '__main__':
    main()
