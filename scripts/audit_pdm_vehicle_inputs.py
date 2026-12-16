#!/usr/bin/env python3
"""Audit the actual vehicles passed to PDM during a diagnostic replay."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.pdm_actor_input_audit import audit_vehicle_inputs


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--trace', type=Path, required=True)
    p.add_argument('--source-trace', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    rows, _, settings = read_trace(args.trace)
    digest = hashlib.sha256(args.source_trace.read_bytes()).hexdigest()
    if settings.get('control_replay_source_sha256') != digest:
        raise ValueError('source trace digest mismatch')
    report = audit_vehicle_inputs(rows)
    report['source_trace_sha256'] = digest
    with args.output.open('x', encoding='utf-8') as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print(json.dumps({'controls': report['sampled_control_count'],
                      'later_vehicle_inputs': len(report['later_first_seen_vehicle_inputs']),
                      'world_input_differences': len(report['world_input_differences'])}))


if __name__ == '__main__':
    main()
