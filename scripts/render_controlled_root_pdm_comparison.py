#!/usr/bin/env python3
"""Render source versus controlled PDM-Lite footage from a saved root bundle."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.controlled_root_pdm_camera_timing import pdm_comparison_timing
from feedback_pipeline.controlled_root_reconstruction_bundle import validate_bundle
from scripts.compare_controlled_camera_frames import compare, load_manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bundle', required=True, type=Path)
    parser.add_argument('--source', required=True, type=Path)
    parser.add_argument('--pdm', required=True, type=Path)
    parser.add_argument('--video', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    if args.video.exists() or args.output.exists():
        raise FileExistsError('comparison output already exists')
    bundle = validate_bundle(json.loads(args.bundle.read_text()))
    source_report = json.loads((args.source / 'report.json').read_text())
    pdm_report = json.loads((args.pdm / 'report.json').read_text())
    source_dir, pdm_dir = args.source / 'source_cameras', args.pdm / 'replay_cameras'
    timing = pdm_comparison_timing(bundle, source_report, pdm_report, load_manifest(source_dir), load_manifest(pdm_dir))
    markers = {timing['selected_boundary']['frame_index']: 'SELECTED BOUNDARY / PDM TAKEOVER',
               timing['synthetic_source_callback']['frame_index']: 'SYNTHETIC CALLBACK - SOURCE ONLY'}
    if len(markers) != 2:
        raise ValueError('boundary and synthetic callback must be distinct video frames')
    result = compare(source_dir, pdm_dir, args.video, markers=markers, max_frames=timing['frames_per_camera'],
                     replay_policy_start=timing['pdm_first_applied_frame_index'])
    result['source_prefix_frames'] = result.pop('prefix_frames')
    result['source_continuation_frames'] = result.pop('continuation_frames')
    result['pdm_prefix_frames'] = timing['pdm_first_applied_frame_index']
    result['pdm_continuation_frames'] = timing['pdm_control_ticks']
    result.update(scope='controlled source versus PDM-Lite footage; not a benchmark event',
        bundle_sha256=bundle['payload_sha256'], timing=timing,
        input_sha256={name: hashlib.sha256(path.read_bytes()).hexdigest() for name, path in {
            'source_report': args.source / 'report.json', 'pdm_report': args.pdm / 'report.json',
            'source_manifest': source_dir / 'manifest.json', 'pdm_manifest': pdm_dir / 'manifest.json'}.items()})
    result['limitations'].append('after takeover, pixel differences compare different policies, not reconstruction accuracy')
    with args.output.open('x') as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
