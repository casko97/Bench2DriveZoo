#!/usr/bin/env python3
"""Render original stored event footage beside a diagnostic PDM replay."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import tempfile

import cv2
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--source-bundle', required=True, type=Path)
parser.add_argument('--feedback-data', required=True, type=Path)
parser.add_argument('--target-trace', required=True, type=Path)
parser.add_argument('--target-video', required=True, type=Path)
parser.add_argument('--output', required=True, type=Path)
parser.add_argument('--diagnostic-boundary-source-frame', type=int,
                    help='explicitly render an experimental boundary inside the original window')
args = parser.parse_args()
bundle = json.loads(args.source_bundle.read_text())
records, _, settings = read_trace(args.target_trace)
if (bundle.get('schema') != 'feedback-benchmark-event-source-v1' or
        settings.get('control_replay_source_sha256') != bundle.get('trace_sha256')):
    raise ValueError('source bundle and diagnostic replay digest differ')
rows = [r for r in records if r.get('kind') == 'diagnostic_pdm_video_frame']
starts = [r for r in records if r.get('kind') == 'diagnostic_pdm_start']
boundary = (bundle['candidate_frame'] if args.diagnostic_boundary_source_frame is None
            else args.diagnostic_boundary_source_frame)
if (len(starts) != 1 or starts[0].get('source_frame') != boundary or not rows or
        any(b['source_frame'] != a['source_frame'] + 1 or b['frame'] != a['frame'] + 1
            for a, b in zip(rows, rows[1:])) or any(r.get('training_ready') is not False for r in rows)):
    raise ValueError('diagnostic frame sequence or boundary invalid')
capture = cv2.VideoCapture(str(args.target_video))
try:
    if not capture.isOpened() or int(capture.get(cv2.CAP_PROP_FRAME_COUNT)) != len(rows):
        raise ValueError('target video frame count does not match trace')
finally:
    capture.release()
if args.output.exists():
    raise FileExistsError(args.output)
with ReadOnlyFeedbackStore(args.feedback_data) as store, tempfile.TemporaryDirectory() as temp:
    window = store.get(bundle['window_id'])
    by_number = {frame.frame_number: frame for frame in (store.get(value) for value in window.frame_ids)}
    if boundary not in by_number or any(row['source_frame'] not in by_number for row in rows):
        raise ValueError('diagnostic boundary or footage is outside original window')
    original_path = Path(temp) / 'source.mp4'
    writer = cv2.VideoWriter(str(original_path), cv2.VideoWriter_fourcc(*'mp4v'), 20, (800, 450))
    if not writer.isOpened():
        raise RuntimeError('source video writer failed')
    try:
        for row in rows:
            frame = by_number[row['source_frame']]
            image = cv2.imdecode(np.frombuffer(store.read_artifact(frame.artifacts['CAM_FRONT']), np.uint8), cv2.IMREAD_UNCHANGED)
            if image is None:
                raise ValueError('source frame cannot be decoded')
            writer.write(cv2.resize(image[:, :, :3], (800, 450)))
    finally:
        writer.release()
    subprocess.run(['ffmpeg', '-v', 'error', '-n', '-i', str(original_path), '-i', str(args.target_video),
                    '-filter_complex', 'hstack=inputs=2', '-c:v', 'libx264', '-pix_fmt', 'yuv420p',
                    '-movflags', '+faststart', str(args.output)], check=True)
print(json.dumps({'output': str(args.output), 'frames': len(rows), 'candidate_frame': bundle['candidate_frame'],
                  'diagnostic_boundary_source_frame': boundary,
                  'scope': 'original source left, recorded-control replay then PDM diagnostic right; not accepted data'}))
