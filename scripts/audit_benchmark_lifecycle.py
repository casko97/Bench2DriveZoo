#!/usr/bin/env python3
"""Summarize actor observation and partial spawn coverage in one benchmark trace."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_lifecycle_audit import audit_lifecycle
from feedback_pipeline.benchmark_trace_compare import read_trace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    before = hashlib.sha256(args.trace.read_bytes()).hexdigest()
    records, frames, settings = read_trace(args.trace)
    report = audit_lifecycle(records, frames, settings)
    after = hashlib.sha256(args.trace.read_bytes()).hexdigest()
    if before != after:
        raise RuntimeError('trace changed during audit')
    report.update(trace=str(args.trace.resolve()), trace_sha256=before)
    text = json.dumps(report, indent=2, allow_nan=False) + '\n'
    with args.output.open('x', encoding='utf-8') as stream:
        stream.write(text)
    print(json.dumps({key: report[key] for key in ('scope', 'replayable_journal', 'route', 'frames',
                                                     'observations', 'spawn_results')}, indent=2))


if __name__ == '__main__':
    main()
