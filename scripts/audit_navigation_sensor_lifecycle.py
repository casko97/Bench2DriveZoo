#!/usr/bin/env python3
"""Summarize sensor lifetime evidence retained in a real event bundle."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.navigation_lifecycle_audit import audit_navigation_lifecycle


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bundle', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    raw = args.bundle.read_bytes()
    bundle = json.loads(raw)
    if bundle.get('schema') != 'feedback-benchmark-event-source-v1':
        raise ValueError('unsupported event bundle')
    result = audit_navigation_lifecycle(bundle['trace_events'], bundle['candidate_frame'])
    result.update(scope='navigation callback observations through event candidate; diagnostic only',
                  bundle_sha256=hashlib.sha256(raw).hexdigest(), candidate_frame=bundle['candidate_frame'],
                  trace_enabled=bundle.get('settings', {}).get('sensor_lifecycle_trace') is True)
    with args.output.open('x') as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps(result['sensors']))


if __name__ == '__main__':
    main()
