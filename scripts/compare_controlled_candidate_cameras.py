#!/usr/bin/env python3
"""Compare a controlled camera capture with a trace-bound original event."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import cv2
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_common_start import CAMERAS
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.common_start_camera_pixels import compare_camera_pixels
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ('source-bundle', 'source-trace', 'replay-trace', 'probe', 'feedback-data', 'capture', 'output-dir'):
        p.add_argument('--' + name, required=True, type=Path)
    args = p.parse_args()
    source_sha, replay_sha = sha(args.source_trace), sha(args.replay_trace)
    bundle, probe = json.loads(args.source_bundle.read_text()), json.loads(args.probe.read_text())
    source, _, _ = read_trace(args.source_trace)
    replay, _, settings = read_trace(args.replay_trace)
    capture = json.loads((args.capture / 'manifest.json').read_text())
    candidate = bundle['candidate_frame']
    markers = [row for row in replay if row.get('kind') == 'replayed_control' and row.get('source_frame') == candidate]
    observations = [row for row in source if row.get('kind') == 'observation' and row.get('frame') == candidate]
    info = probe.get('camera_capture', {})
    if (bundle.get('schema') != 'feedback-benchmark-event-source-v1' or bundle.get('trace_sha256') != source_sha or
            probe.get('source_trace_sha256') != replay_sha or settings.get('control_replay_source_sha256') != source_sha or
            len(markers) != 1 or len(observations) != 1 or info.get('original_source_frame') != candidate or
            info.get('source_replay_frame') != markers[0]['frame'] or
            capture.get('schema') != 'controlled-candidate-cameras-v1' or capture.get('training_ready') is not False or
            capture.get('target_frame') != info.get('target_frame') or set(capture.get('cameras', {})) != set(CAMERAS)):
        raise ValueError('camera capture or trace binding mismatch')
    args.output_dir.mkdir(parents=True, exist_ok=False)
    metrics = {}
    with ReadOnlyFeedbackStore(args.feedback_data) as store:
        frame = store.get('{}:{}'.format(bundle['run_id'], candidate))
        for name in CAMERAS:
            data = store.read_artifact(frame.artifacts[name])
            item = capture['cameras'][name]
            if item.get('file') != name + '.png':
                raise ValueError('invalid camera filename')
            target_data = (args.capture / item['file']).read_bytes()
            if hashlib.sha256(target_data).hexdigest() != item['png_sha256']:
                raise ValueError('target PNG digest mismatch')
            a, b = [cv2.imdecode(np.frombuffer(value, np.uint8), cv2.IMREAD_UNCHANGED)
                    for value in (data, target_data)]
            if a is None or b is None:
                raise ValueError('camera image decode failed')
            right = {'shape': item['shape'], 'dtype': item['dtype'], 'sha256': item['raw_sha256']}
            # Limits are maximally permissive here: this measures differences and
            # deliberately does not establish common-start acceptance.
            metric = compare_camera_pixels((a, b), observations[0]['sensors'][name], right, 255., 255.)
            metric.pop('within_limits')
            metric.pop('mean_limit')
            metric.pop('tile_mean_limit')
            metrics[name] = metric
            pair = np.concatenate((a[:, :, :3], b[:, :, :3]), axis=1)
            if not cv2.imwrite(str(args.output_dir / (name + '_side_by_side.png')), pair):
                raise RuntimeError('failed to write comparison image')
    if sha(args.source_trace) != source_sha or sha(args.replay_trace) != replay_sha:
        raise ValueError('trace changed during camera comparison')
    report = {'scope': 'one original versus controlled candidate camera frame; no acceptance',
              'training_ready': False, 'source_trace_sha256': source_sha, 'replay_trace_sha256': replay_sha,
              'source_frame': candidate, 'target_frame': capture['target_frame'], 'cameras': metrics,
              'limitations': ['camera render-time pose and hidden state not validated',
                              'pixel similarity does not establish policy-input equivalence',
                              'controlled scene omits benchmark scenario state']}
    with (args.output_dir / 'comparison.json').open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'cameras': len(metrics), 'source_frame': candidate, 'training_ready': False}))


if __name__ == '__main__':
    main()
