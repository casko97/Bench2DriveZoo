#!/usr/bin/env python3
"""Render a time-annotated controlled source/fresh-process camera comparison."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.controlled_root_camera_timing import comparison_timing
from feedback_pipeline.controlled_root_reconstruction_bundle import validate_bundle
from scripts.compare_controlled_camera_frames import compare, load_manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bundle', required=True, type=Path)
    parser.add_argument('--source', required=True, type=Path, help='source capture output directory')
    parser.add_argument('--replay', required=True, type=Path, help='fresh-process reconstruction output directory')
    parser.add_argument('--video', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    if args.video.exists() or args.output.exists():
        raise FileExistsError('comparison output already exists')
    bundle = validate_bundle(json.loads(args.bundle.read_text()))
    source_report = json.loads((args.source / 'report.json').read_text())
    replay_report = json.loads((args.replay / 'report.json').read_text())
    source_dir, replay_dir = args.source / 'source_cameras', args.replay / 'replay_cameras'
    timing = comparison_timing(bundle, source_report, replay_report, load_manifest(source_dir), load_manifest(replay_dir))
    markers = {timing['selected_boundary']['frame_index']: 'SELECTED BOUNDARY',
               timing['synthetic_source_callback']['frame_index']: 'SYNTHETIC CALLBACK - SOURCE ONLY'}
    if len(markers) != 2:
        raise ValueError('boundary and synthetic callback must be distinct video frames')
    result = compare(source_dir, replay_dir, args.video, markers=markers)
    result.update(bundle_sha256=bundle['payload_sha256'], timing=timing,
                  input_sha256={name: hashlib.sha256(path.read_bytes()).hexdigest() for name, path in {
                      'source_report': args.source / 'report.json', 'replay_report': args.replay / 'report.json',
                      'source_manifest': source_dir / 'manifest.json', 'replay_manifest': replay_dir / 'manifest.json'}.items()})
    with args.output.open('x') as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
