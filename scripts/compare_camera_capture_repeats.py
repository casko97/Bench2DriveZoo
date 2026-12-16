#!/usr/bin/env python3
"""Compare sampled original and two controlled real-camera captures."""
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


def load_image(path, digest):
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != digest:
        raise ValueError('image digest mismatch')
    image = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_UNCHANGED)
    if image is None or image.ndim != 3 or image.shape[2] < 3:
        raise ValueError('invalid image')
    return image[:, :, :3]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ('pair', 'replay-trace', 'repeat-probe', 'repeat-sensors', 'output', 'montage'):
        p.add_argument('--' + arg, required=True, type=Path)
    p.add_argument('--repeat-label', default='Repeat: camera only')
    args = p.parse_args()
    pair_raw, probe_raw = args.pair.read_bytes(), args.repeat_probe.read_bytes()
    pair, probe = json.loads(pair_raw), json.loads(probe_raw)
    sensor_raw = (args.repeat_sensors / 'manifest.json').read_bytes()
    capture = json.loads(sensor_raw)
    _, _, replay_settings = read_trace(args.replay_trace)
    if (pair.get('schema') != 'feedback-partial-reconstruction-pair-merged-v1' or
            probe.get('source_trace_sha256') != hashlib.sha256(args.replay_trace.read_bytes()).hexdigest() or
            replay_settings.get('control_replay_source_sha256') != pair.get('source_trace_sha256') or
            probe.get('status') != 'completed' or not probe.get('scenario_recorded_controls_scope') or
            probe.get('training_ready') is not False or capture.get('status') != 'complete' or
            capture.get('candidate_original_frame') != pair.get('candidate_source_frame') or
            capture.get('candidate_target_frame') != probe.get('camera_capture', {}).get('target_frame') or
            probe.get('event_sensors', {}).get('manifest') != str(args.repeat_sensors / 'manifest.json')):
        raise ValueError('incompatible capture provenance')
    frames = {r['original_source_frame']: r for r in capture['frames']}
    if len(frames) != len(capture['frames']):
        raise ValueError('duplicate repeat capture frames')
    samples = {r['original_source_frame']: r for r in pair['samples']}
    rows, montage_images = [], None
    for offset in (-20, 0, 20, 40, 60):
        frame = pair['candidate_source_frame'] + offset
        sample, repeat = samples[frame], frames[frame]
        if sample['reconstructed']['policy'] != 'recorded_source_control':
            raise ValueError('source pair does not use recorded controls')
        stats = {}
        for name in CAMERAS:
            original = sample['original']['cameras'][name]
            previous = sample['reconstructed']['cameras'][name]
            current = repeat['cameras'][name]
            if Path(current['file']).name != current['file'] or current['target_frame'] != repeat['target_frame']:
                raise ValueError('invalid repeat camera path or frame')
            images = [load_image(Path(original['path']), original['sha256']),
                      load_image(Path(previous['path']), previous['sha256']),
                      load_image(args.repeat_sensors / current['file'], current['file_sha256'])]
            if len({x.shape for x in images}) != 1:
                raise ValueError('camera dimensions differ')
            def difference(a, b):
                return float(np.abs(a.astype(np.int16)-b.astype(np.int16)).mean())
            stats[name] = {'original_vs_previous': difference(images[0], images[1]),
                           'original_vs_repeat': difference(images[0], images[2]),
                           'previous_vs_repeat': difference(images[1], images[2])}
            if offset == 20 and name == 'CAM_FRONT':
                montage_images = images
        rows.append({'relative_time_seconds': offset*.05, 'source_frame': frame, 'cameras': stats})
    if args.montage.exists() or args.output.exists() or montage_images is None:
        raise ValueError('output exists or montage image missing')
    panels = []
    for label, image in zip(('Original', 'Previous: LiDAR', args.repeat_label), montage_images):
        panel = np.zeros((480, 800, 3), dtype=np.uint8)
        panel[30:] = cv2.resize(image, (800, 450))
        cv2.putText(panel, label + ' at +1.0s', (8, 22), cv2.FONT_HERSHEY_SIMPLEX, .6, (255, 255, 255), 1)
        panels.append(panel)
    if not cv2.imwrite(str(args.montage), np.concatenate(panels, axis=1)):
        raise RuntimeError('montage write failed')
    report = {'scope': 'sampled camera repeat comparison, diagnostic only', 'training_ready': False,
              'pair_sha256': hashlib.sha256(pair_raw).hexdigest(),
              'repeat_probe_sha256': hashlib.sha256(probe_raw).hexdigest(),
              'repeat_manifest_sha256': hashlib.sha256(sensor_raw).hexdigest(),
              'samples': rows, 'montage': str(args.montage.resolve()),
              'limitations': ['weather and renderer state are not controlled independently',
                              'the second run also observes the environment',
                              'differences are not an acceptance criterion or proof of artifact cause']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'samples': len(rows), 'front': [r['cameras']['CAM_FRONT'] for r in rows]}))


if __name__ == '__main__':
    main()
