#!/usr/bin/env python3
"""Derive diagnostic VAD boundary targets using the project's dataset loader."""
import argparse
import ast
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.partial_pair_actor_annotations import load_vad_mapping
from feedback_pipeline.partial_pair_temporal import build_branch_infos, derive_boundary_targets, derive_boundary_detection


def sha(data):
    return hashlib.sha256(data).hexdigest()


def classes_from_config(path):
    tree = ast.parse(path.read_text())
    matches = [node for node in tree.body if isinstance(node, ast.Assign) and
               any(isinstance(target, ast.Name) and target.id == 'class_names' for target in node.targets)]
    if len(matches) != 1:
        raise ValueError('VAD class_names missing or ambiguous')
    classes = ast.literal_eval(matches[0].value)
    if not isinstance(classes, list) or not classes or any(not isinstance(x, str) for x in classes):
        raise ValueError('unsupported VAD class_names')
    return classes


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--pair', required=True, type=Path)
    p.add_argument('--annotations', required=True, type=Path)
    p.add_argument('--vad-config', required=True, type=Path)
    p.add_argument('--output', required=True, type=Path)
    args = p.parse_args()
    raw, annotations_raw = args.pair.read_bytes(), args.annotations.read_bytes()
    pair, annotations = json.loads(raw), json.loads(annotations_raw)
    if (pair.get('schema') != 'feedback-partial-reconstruction-pair-merged-v1' or
            pair.get('training_ready') is not False or
            annotations.get('schema') != 'feedback-partial-pair-actor-annotations-v1' or
            annotations.get('training_ready') is not False or annotations.get('pair_sha256') != sha(raw) or
            annotations.get('vad_config_sha256') != sha(args.vad_config.read_bytes())):
        raise ValueError('incompatible pair, actor annotations or VAD configuration')
    samples = pair['samples']
    candidate = pair['candidate_source_frame']
    if ([s['original_source_frame'] for s in samples] != list(range(candidate-20, candidate+61, 2)) or
            any(abs(s['relative_time_seconds']-(s['original_source_frame']-candidate)*.05) > 1e-8 for s in samples)):
        raise ValueError('paired samples are not a complete 10 Hz boundary window')
    anchor = next(i for i, sample in enumerate(samples) if sample['original_source_frame'] == candidate)
    mapping, classes = load_vad_mapping(args.vad_config), classes_from_config(args.vad_config)
    from mmcv.datasets.B2D_vad_dataset import B2D_VAD_Dataset
    branches = {}
    for branch in ('original', 'reconstructed'):
        infos, omissions = build_branch_infos(pair, annotations, branch)
        targets = derive_boundary_targets(B2D_VAD_Dataset, infos, anchor, mapping, classes)
        targets['detection_after_point_filter'] = derive_boundary_detection(
            B2D_VAD_Dataset, infos, anchor, mapping, classes)
        targets['omissions'] = omissions
        branches[branch] = targets
    loader_path = Path(__file__).resolve().parents[1] / 'mmcv/datasets/B2D_vad_dataset.py'
    result = {'schema': 'feedback-partial-pair-vad-temporal-v1', 'training_ready': False,
              'scope': 'boundary-frame VAD loader outputs from partial paired observations',
              'pair_sha256': sha(raw), 'annotations_sha256': sha(annotations_raw),
              'vad_config_sha256': sha(args.vad_config.read_bytes()), 'vad_loader_sha256': sha(loader_path.read_bytes()),
              'anchor_source_frame': candidate, 'sample_interval_frames': 5, 'sample_period_seconds': .5,
              'past_steps': 2, 'future_steps': 6, 'branches': branches,
              'limitations': ['estimated boxes and rigid-mount transforms are not validated dataset ground truth',
                  'actor identities are episode-local and original actor observations are radius-limited',
                  'source-control history is reconstructed; PDM starts at the boundary',
                  'commands, full map/traffic annotations and complete simulator state remain unverified']}
    with args.output.open('x') as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'anchor': candidate, 'original_actors': len(branches['original']['actors']),
                      'reconstructed_actors': len(branches['reconstructed']['actors']),
                      'detection_boxes_after_point_filter': {
                          k: len(v['detection_after_point_filter']['kept_actor_ids']) for k, v in branches.items()},
                      'future_masks': {k: v['ego_future_mask'] for k, v in branches.items()},
                      'training_ready': False}))


if __name__ == '__main__':
    main()
