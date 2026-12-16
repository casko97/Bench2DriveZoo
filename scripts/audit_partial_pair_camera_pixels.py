#!/usr/bin/env python3
"""Measure selected paired camera differences without treating them as acceptance."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import cv2
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_common_start import CAMERAS


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--pair', required=True, type=Path)
    p.add_argument('--output', required=True, type=Path)
    p.add_argument('--offsets', nargs='+', type=int, default=[-20, 0, 20, 40, 60])
    args = p.parse_args()
    raw = args.pair.read_bytes()
    pair = json.loads(raw)
    if pair.get('schema') != 'feedback-partial-reconstruction-pair-merged-v1' or pair.get('training_ready') is not False:
        raise ValueError('unsupported paired manifest')
    by_frame = {s['original_source_frame']: s for s in pair['samples']}
    if len(by_frame) != len(pair['samples']) or len(set(args.offsets)) != len(args.offsets):
        raise ValueError('duplicate frames or offsets')
    rows = []
    for offset in args.offsets:
        frame = pair['candidate_source_frame'] + offset
        sample = by_frame[frame]
        if sample['reconstructed']['policy'] != 'recorded_source_control':
            raise ValueError('camera comparison requires matching recorded controls')
        cameras = {}
        for name in CAMERAS:
            images = []
            for branch in ('original', 'reconstructed'):
                ref = sample[branch]['cameras'][name]
                data = Path(ref['path']).read_bytes()
                if hashlib.sha256(data).hexdigest() != ref['sha256']:
                    raise ValueError('camera artifact digest differs')
                image = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_UNCHANGED)
                if image is None or image.ndim != 3 or image.shape[2] < 3:
                    raise ValueError('camera image missing or invalid')
                images.append(image)
            if images[0].shape != images[1].shape:
                raise ValueError('camera image dimensions differ')
            diff = np.abs(images[0][:, :, :3].astype(np.int16) - images[1][:, :, :3].astype(np.int16))
            cameras[name] = {'mean_absolute_bgr': float(diff.mean()),
                             'fraction_pixels_differing': float(np.any(diff != 0, axis=2).mean())}
        rows.append({'source_frame': frame, 'relative_time_seconds': sample['relative_time_seconds'], 'cameras': cameras})
    report = {'scope': 'sampled camera pixel comparison, diagnostic only', 'training_ready': False,
              'pair_sha256': hashlib.sha256(raw).hexdigest(), 'samples': rows,
              'limitations': ['camera and weather differences do not by themselves establish scene equivalence',
                              'sampled pixels do not establish model-input or scenario validity']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'samples': len(rows), 'front_mean_absolute_bgr': [r['cameras']['CAM_FRONT']['mean_absolute_bgr'] for r in rows]}))


if __name__ == '__main__':
    main()
