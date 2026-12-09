#!/usr/bin/env python3
"""Package an audited controlled source/PDM pair; never creates preference labels."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.controlled_root_pdm_pair import build_pair
from feedback_pipeline.controlled_root_reconstruction_bundle import validate_bundle
from scripts.compare_controlled_camera_frames import load_manifest, read_image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bundle', required=True, type=Path)
    parser.add_argument('--source', required=True, type=Path)
    parser.add_argument('--pdm', required=True, type=Path)
    parser.add_argument('--output-dir', required=True, type=Path)
    args = parser.parse_args()
    if args.output_dir.exists():
        raise FileExistsError(args.output_dir)
    files = {'bundle': args.bundle, 'source_report': args.source / 'report.json', 'pdm_report': args.pdm / 'report.json',
             'rollout': args.pdm / 'pdm_rollout.json', 'pdm_navigation': args.pdm / 'replay_navigation.json',
             'source_manifest': args.source / 'source_cameras' / 'manifest.json',
             'pdm_manifest': args.pdm / 'replay_cameras' / 'manifest.json'}
    loaded = {name: json.loads(path.read_text()) for name, path in files.items()}
    bundle = validate_bundle(loaded['bundle'])
    source_dir, pdm_dir = args.source / 'source_cameras', args.pdm / 'replay_cameras'
    pair = build_pair(bundle, loaded['source_report'], loaded['pdm_report'], loaded['rollout'], loaded['pdm_navigation'],
                      load_manifest(source_dir), load_manifest(pdm_dir))
    pair['input_sha256'] = {name: hashlib.sha256(path.read_bytes()).hexdigest() for name, path in files.items()}
    args.output_dir.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='.controlled-root-pair-', dir=str(args.output_dir.parent)) as temporary:
        staging = Path(temporary) / 'pair'
        images = staging / 'images'
        images.mkdir(parents=True)
        checked = {}
        def preserve(directory, references):
            result = {}
            for name, info in references.items():
                key = (str(directory.resolve()), info['path'], info['sha256'])
                if key not in checked:
                    read_image(directory, info)
                    content = (directory / info['path']).read_bytes()
                    digest = hashlib.sha256(content).hexdigest()
                    if digest != info['sha256']:
                        raise ValueError('camera image changed while packaging')
                    destination = images / (digest + '.png')
                    if not destination.exists():
                        destination.write_bytes(content)
                    checked[key] = {'sha256': digest, 'path': 'images/' + digest + '.png'}
                result[name] = dict(checked[key])
            return result
        for row in pair['history']:
            row['source_images'] = preserve(source_dir, row['source_images'])
            row['pdm_images'] = preserve(pdm_dir, row['pdm_images'])
        for row in pair['paired_ticks']:
            row['source']['images'] = preserve(source_dir, row['source']['images'])
            row['pdm']['images'] = preserve(pdm_dir, row['pdm']['images'])
        pair['unique_image_artifacts'] = len(list(images.iterdir()))
        with (staging / 'manifest.json').open('x') as out:
            json.dump(pair, out, sort_keys=True, indent=2, allow_nan=False)
            out.write('\n')
        if args.output_dir.exists():
            raise FileExistsError(args.output_dir)
        os.rename(staging, args.output_dir)
    print(json.dumps({'scope': pair['scope'], 'history_frames': len(pair['history']),
                      'paired_ticks': len(pair['paired_ticks']), 'unique_image_artifacts': pair['unique_image_artifacts'],
                      'eligible_for_training': pair['eligible_for_training'], 'manifest': str(args.output_dir / 'manifest.json')}, indent=2))


if __name__ == '__main__':
    main()
