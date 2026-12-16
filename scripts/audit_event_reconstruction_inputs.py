#!/usr/bin/env python3
"""Check exported source metadata for diagnostic reconstruction inputs."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.event_source_readiness import assess_reconstruction_inputs


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bundle', required=True, type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--require-eligible', action='store_true')
    args = parser.parse_args()
    raw = args.bundle.read_bytes()
    bundle = json.loads(raw)
    if bundle.get('schema') != 'feedback-benchmark-event-source-v1':
        raise ValueError('unsupported event source bundle')
    report = assess_reconstruction_inputs(bundle)
    report['source_bundle_sha256'] = hashlib.sha256(raw).hexdigest()
    report['limitations'].append('this metadata check does not re-read trace or sensor artifact bytes')
    payload = json.dumps(report, indent=2, allow_nan=False) + '\n'
    if args.output:
        with args.output.open('x') as out:
            out.write(payload)
    print(payload, end='')
    return int(args.require_eligible and report['status'] != 'eligible_for_diagnostic_probe')


if __name__ == '__main__':
    sys.exit(main())
