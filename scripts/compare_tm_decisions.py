#!/usr/bin/env python3
"""Compare source and reconstruction TM decision traces for mapped actors."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from feedback_pipeline.tm_decision_compare import compare_decisions, read_decisions


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source', required=True, type=Path)
    p.add_argument('--target', required=True, type=Path)
    p.add_argument('--reconstruction', required=True, type=Path)
    p.add_argument('--output', required=True, type=Path)
    p.add_argument('--actor-id', type=int, action='append', required=True)
    p.add_argument('--offsets', type=int, default=30)
    args = p.parse_args()
    if args.output.exists() or not 1 <= args.offsets <= 61 or len(args.actor_id) != len(set(args.actor_id)):
        raise ValueError('invalid output, actor list or offset count')
    hashes = {name: digest(getattr(args, name)) for name in ('source', 'target', 'reconstruction')}
    source, target = read_decisions(args.source), read_decisions(args.target)
    report = json.loads(args.reconstruction.read_text())
    if (report.get('training_ready') is not False or type(report.get('source_frame')) is not int or
            not report.get('follow_observations')):
        raise ValueError('invalid diagnostic reconstruction report')
    mapping = report.get('diagnostic_actor_mapping', report['source_vehicle_restore']['actor_mapping'])
    full_mapping = {int(source_id): target_id for source_id, target_id in mapping.items()}
    chosen = {actor_id: full_mapping[actor_id] for actor_id in args.actor_id}
    target_anchor = report['follow_observations'][0]['target_frame'] - 1
    result = compare_decisions(source, target, report['source_frame'], target_anchor, chosen, range(args.offsets),
                               reference_mapping=full_mapping)
    if any(digest(getattr(args, name)) != value for name, value in hashes.items()):
        raise RuntimeError('input changed during comparison')
    result['input_sha256'] = hashes
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + '\n')
    print(json.dumps({'compared': len(result['comparisons']), 'unavailable': len(result['unavailable']),
                      'training_ready': False}))


if __name__ == '__main__':
    main()
