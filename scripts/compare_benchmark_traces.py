#!/usr/bin/env python3
"""Compare two complete benchmark traces, reporting the first difference by category."""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import compare_manifests, compare_traces, read_trace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace_a')
    parser.add_argument('trace_b')
    parser.add_argument('--manifest-a')
    parser.add_argument('--manifest-b')
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    if bool(args.manifest_a) != bool(args.manifest_b):
        parser.error('supply both manifests or neither')
    a, b = read_trace(args.trace_a), read_trace(args.trace_b)
    report = compare_traces(*a, *b)
    report['input_manifest_comparison'] = (compare_manifests(json.loads(Path(args.manifest_a).read_text()),
        json.loads(Path(args.manifest_b).read_text())) if args.manifest_a else None)
    report.update(trace_a=str(Path(args.trace_a).resolve()), trace_b=str(Path(args.trace_b).resolve()))
    text = json.dumps(report, indent=2, allow_nan=False) + '\n'
    with Path(args.output).open('x', encoding='utf-8') as stream:
        stream.write(text)
    print(text, end='')


if __name__ == '__main__':
    main()
