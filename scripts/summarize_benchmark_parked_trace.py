#!/usr/bin/env python3
"""Summarize parked-vehicle observations in a complete benchmark trace."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_parked_trace_summary import summarize_parked_spawns
from feedback_pipeline.benchmark_trace_compare import read_trace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    before = hashlib.sha256(args.trace.read_bytes()).hexdigest()
    records, _, settings = read_trace(args.trace)
    result = summarize_parked_spawns(records)
    if hashlib.sha256(args.trace.read_bytes()).hexdigest() != before:
        raise RuntimeError('trace changed during summary')
    result.update(trace=str(args.trace.resolve()), trace_sha256=before, route=settings.get('scenario'),
                  parked_mutation_trace=settings.get('parked_mutation_trace'))
    with args.output.open('x', encoding='utf-8') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print(json.dumps({key: result[key] for key in ('scope', 'route', 'parked_mutation_trace', 'counts',
                                                    'unmatched_begin_ids', 'unmatched_end_ids')}, indent=2))


if __name__ == '__main__':
    main()
