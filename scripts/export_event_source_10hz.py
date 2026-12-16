#!/usr/bin/env python3
"""Export a verified, source-only 10 Hz diagnostic event manifest."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.lidar_capture import decode_lidar_points
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore

CAMERAS = ('CAM_FRONT', 'CAM_FRONT_LEFT', 'CAM_FRONT_RIGHT',
           'CAM_BACK', 'CAM_BACK_LEFT', 'CAM_BACK_RIGHT')


def sha(data):
    return hashlib.sha256(data).hexdigest()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source-bundle', required=True, type=Path)
    p.add_argument('--feedback-data', required=True, type=Path)
    p.add_argument('--output', required=True, type=Path)
    args = p.parse_args()
    raw = args.source_bundle.read_bytes()
    bundle = json.loads(raw)
    if bundle.get('schema') != 'feedback-benchmark-event-source-v1' or bundle.get('replayable') is not False:
        raise ValueError('unsupported event source bundle')
    candidate = bundle.get('candidate_frame')
    if type(candidate) is not int or bundle['settings'].get('fixed_delta_seconds') != .05:
        raise ValueError('requires an integer candidate and 20 Hz source')
    ticks = {row['frame']: row for row in bundle['ticks']}
    if len(ticks) != len(bundle['ticks']):
        raise ValueError('duplicate bundle frame')
    with ReadOnlyFeedbackStore(args.feedback_data) as store:
        anchor = store.get(bundle['anchor_id'], verify_artifacts=False)
        trigger = store.get(anchor.trigger_id, verify_artifacts=False)
        window = store.get(bundle['window_id'], verify_artifacts=False)
        if (window.status != 'complete' or window.trigger_id != trigger.id or
                trigger.run_id != bundle['run_id'] or anchor.frame_id != '{}:{}'.format(bundle['run_id'], candidate)):
            raise ValueError('event and anchor do not match complete source window')
        window_ids = set(window.frame_ids)
        samples = []
        for offset in range(-10, 31):
            number = candidate + 2 * offset
            frame_id = '{}:{}'.format(bundle['run_id'], number)
            if frame_id not in window_ids or number not in ticks:
                raise ValueError('required history or horizon missing at frame {}'.format(number))
            frame = store.get(frame_id, verify_artifacts=False)
            tick = ticks[number]
            obs = tick['observation']
            if (frame.frame_number != number or abs(frame.simulation_time_seconds - obs['elapsed_seconds']) > 1e-6 or
                    frame.policy_context.get('benchmark_submitted_command') != tick['submitted_control']['submitted_command']):
                raise ValueError('source frame, time or command mismatch')
            if frame.policy_context.get('sensor_values') != {name: obs['sensors'][name] for name in ('GPS', 'IMU', 'SPEED')}:
                raise ValueError('source navigation observations do not match trace')
            refs = {}
            for name in CAMERAS + ('LIDAR_TOP',):
                artifact = frame.artifacts[name]
                data = store.read_artifact(artifact)
                array = (decode_lidar_points(data) if name == 'LIDAR_TOP' else
                         cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_UNCHANGED))
                item = obs['sensors'][name]
                if (array is None or item['frame'] != number or frame.metadata['sensor_frames'].get(name) != number or
                        str(array.dtype) != item['dtype'] or list(array.shape) != item['shape'] or
                        sha(array.tobytes()) != item['sha256']):
                    raise ValueError('sensor artifact and source trace mismatch: {} frame {}'.format(name, number))
                refs[name] = {'sha256': artifact.digest, 'size': artifact.size, 'media_type': artifact.media_type}
            samples.append({'source_frame': number, 'time_seconds': frame.simulation_time_seconds,
                            'relative_time_seconds': offset / 10, 'frame_record_id': frame.id,
                            'artifacts': refs, 'ego_state': frame.ego_state,
                            'actor_states': frame.actor_states, 'traffic_lights': frame.traffic_lights,
                            'policy_context': frame.policy_context})
    base = samples[10]['time_seconds']
    if any(abs(row['time_seconds'] - base - row['relative_time_seconds']) > 1e-5 for row in samples):
        raise ValueError('sample times are not aligned to 10 Hz')
    result = {'schema': 'feedback-source-event-10hz-diagnostic-v1', 'training_ready': False,
              'scope': 'original source observations only; no reconstructed or PDM continuation',
              'source_bundle_sha256': sha(raw), 'trace_sha256': bundle['trace_sha256'],
              'feedback_data': str(args.feedback_data.resolve()), 'candidate_frame': candidate,
              'trigger_frame': bundle['trigger_frame'], 'anchor_id': anchor.id, 'window_id': window.id,
              'sample_rate_hz': 10, 'samples': samples,
              'limitations': ['source bundle provenance and trace are not independently revalidated here',
                              'LiDAR artifacts are raw 20 Hz half-sweeps, not minisplit merged clouds',
                              'camera calibration and open-loop schema must be validated separately',
                              'no reconstruction, counterfactual rollout or training acceptance']}
    with args.output.open('x', encoding='utf-8') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print(json.dumps({'samples': len(samples), 'candidate_frame': candidate, 'training_ready': False}))


if __name__ == '__main__':
    main()
