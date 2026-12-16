#!/usr/bin/env python3
"""Render diagnostic VAD history and PDM continuation as paired JPEG frames."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore


def comparison_limitations(bundle):
    limitations = ['PDM begins after one recorded-control warm-up frame', 'scenario and TM are partial',
                   'frame alignment is diagnostic']
    hybrid_disabled = bundle.get('settings', {}).get('diagnostic_tm_hybrid_disabled')
    if hybrid_disabled is True:
        limitations.append('source used hybrid physics disabled')
    elif hybrid_disabled is not False:
        limitations.append('source hybrid setting is not recorded')
    return limitations


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('bundle', 'feedback-data', 'sensor-manifest', 'output-dir'):
        parser.add_argument('--' + name, required=True, type=Path)
    args = parser.parse_args()
    bundle = json.loads(args.bundle.read_text())
    manifest = json.loads(args.sensor_manifest.read_text())
    candidate = bundle['candidate_frame']
    if (manifest.get('status') != 'complete' or not manifest.get('post_only') or
            manifest.get('candidate_original_frame') != candidate or manifest.get('training_ready') is not False):
        raise ValueError('sensor manifest is not a complete diagnostic continuation of this candidate')
    by_source = {row['original_source_frame']: row for row in manifest['frames'] if 'cameras' in row}
    offsets = list(range(-20, 61, 2))
    if any(candidate + offset not in by_source for offset in offsets if offset > 0):
        raise ValueError('post-checkpoint front-camera frames are incomplete')
    args.output_dir.mkdir(parents=True, exist_ok=False)
    with ReadOnlyFeedbackStore(args.feedback_data) as store:
        for index, offset in enumerate(offsets):
            frame = candidate + offset
            source = store.get('{}:{}'.format(bundle['run_id'], frame))
            source_bytes = store.read_artifact(source.artifacts['CAM_FRONT'])
            original = cv2.imdecode(np.frombuffer(source_bytes, dtype=np.uint8), cv2.IMREAD_COLOR)
            if original is None:
                raise ValueError('cannot decode source camera frame {}'.format(frame))
            if offset <= 0:
                continuation = original
                right_label = 'Shared VAD history' if offset < 0 else 'Checkpoint: source frame'
            else:
                camera = by_source[frame]['cameras']['CAM_FRONT']
                data = (args.sensor_manifest.parent / camera['file']).read_bytes()
                if hashlib.sha256(data).hexdigest() != camera['file_sha256']:
                    raise ValueError('PDM camera digest mismatch')
                continuation = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
                if continuation is None:
                    raise ValueError('cannot decode PDM camera frame {}'.format(frame))
                right_label = 'PDM diagnostic continuation'
            left = cv2.resize(original, (800, 450), interpolation=cv2.INTER_AREA)
            right = cv2.resize(continuation, (800, 450), interpolation=cv2.INTER_AREA)
            image = np.concatenate((left, right), axis=1)
            cv2.rectangle(image, (0, 0), (1600, 38), (0, 0, 0), -1)
            cv2.putText(image, 'Original VAD', (10, 26), cv2.FONT_HERSHEY_SIMPLEX, .7, (255, 255, 255), 2)
            cv2.putText(image, right_label, (810, 26), cv2.FONT_HERSHEY_SIMPLEX, .7, (255, 255, 255), 2)
            cv2.putText(image, '{:+.2f}s'.format(offset * .05), (1470, 26), cv2.FONT_HERSHEY_SIMPLEX, .7,
                        (255, 255, 255), 2)
            if not cv2.imwrite(str(args.output_dir / '{:03d}.jpg'.format(index)), image,
                               [cv2.IMWRITE_JPEG_QUALITY, 92]):
                raise RuntimeError('failed to write comparison frame')
    (args.output_dir / 'manifest.json').write_text(json.dumps({
        'training_ready': False, 'frames': len(offsets), 'fps': 10, 'candidate_source_frame': candidate,
        'scope': 'source VAD history in both panels through checkpoint; original VAD and partial-reconstruction PDM afterward',
        'limitations': comparison_limitations(bundle)}, indent=2))
    print(json.dumps({'frames': len(offsets), 'training_ready': False}))


if __name__ == '__main__':
    main()
