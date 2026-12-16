#!/usr/bin/env python3
"""Exercise bounded recording with real sensor payloads and artificial events."""
import argparse
import json
import sys
import time
from pathlib import Path
import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline import CollectionRun, TrainingRound
from feedback_pipeline.controlled_backpressure import enqueue_with_backpressure
from feedback_pipeline.lidar_capture import decode_lidar_points
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore
from feedback_pipeline.window_recorder import AsyncWindowRecorder, CapturedFrame

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--feedback-data', type=Path, required=True)
parser.add_argument('--window', required=True)
parser.add_argument('--output-dir', type=Path, required=True)
args = parser.parse_args()
source, dest = args.feedback_data, args.output_dir
dest.mkdir(parents=True, exist_ok=False)
original = AsyncWindowRecorder._persist
def delayed(self, *args):
    time.sleep(3)
    return original(self, *args)
AsyncWindowRecorder._persist = delayed
waits = []
with ReadOnlyFeedbackStore(source) as store:
    win = store.get(args.window)
    if win.kind != 'event_window' or len(win.frame_ids) < 14:
        raise ValueError('source window must contain at least 14 frames')
    rows = [store.get(i) for i in win.frame_ids[:14]]
    required = {'CAM_FRONT', 'CAM_FRONT_LEFT', 'CAM_FRONT_RIGHT', 'CAM_BACK',
                'CAM_BACK_LEFT', 'CAM_BACK_RIGHT', 'bev', 'LIDAR_TOP'}
    if any(not required.issubset(row.artifacts) for row in rows):
        raise ValueError('each source frame must contain the seven cameras and LiDAR')
    recorder = AsyncWindowRecorder(dest / 'feedback_data', TrainingRound('stress-round'),
        CollectionRun('stress-run', round_id='stress-round'), before=.1, after=.1,
        queue_size=4, max_bytes=1536 * 1024 * 1024, max_raw_bytes=128 * 1024 * 1024)
    for i, row in enumerate(rows):
        sensors = {}
        for name, artifact in row.artifacts.items():
            data = store.read_artifact(artifact)
            image = decode_lidar_points(data) if name == 'LIDAR_TOP' else cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_UNCHANGED)
            if image is None:
                raise ValueError('image decode failed: ' + name)
            sensors[name] = (i, image)
        captured = CapturedFrame(i, i * .05, row.ego_state, row.actor_states, row.traffic_lights,
                                  row.policy_context, sensors)
        waits.append(enqueue_with_backpressure(recorder, captured, timeout=90))
        if i in (3, 7):
            recorder.trigger({'frame': i, 'simulation_time_seconds': i * .05,
                'type': 'collision', 'evidence': {'source': 'controlled_stress_trigger'}})
    recorder.close()
with ReadOnlyFeedbackStore(dest / 'feedback_data') as out:
    windows = [out.get(i) for i in out.list_ids('event_window')]
    result = {'scope': 'controlled stress: real recorded sensor payloads, artificial triggers and 3s delay per save',
              'training_ready': False, 'frames_submitted': len(rows), 'wait_count': sum(w > 0 for w in waits),
              'total_wait_seconds': sum(waits), 'max_wait_seconds': max(waits),
              'dropped_frames': recorder.dropped_frames, 'save_count': recorder.persistence_count,
              'persistence_seconds': recorder.persistence_seconds,
              'windows': [{'status': w.status, 'reason': w.reason, 'frames': len(w.frame_ids)} for w in windows]}
    (dest / 'report.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result), flush=True)
