#!/usr/bin/env python3
"""Summarize background Traffic Manager calls from a complete benchmark trace."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_background_tm_summary import summarize_background_tm
from feedback_pipeline.benchmark_trace_compare import read_trace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    digest = hashlib.sha256(args.trace.read_bytes()).hexdigest()
    records, _, settings = read_trace(args.trace)
    result = summarize_background_tm(records)
    if hashlib.sha256(args.trace.read_bytes()).hexdigest() != digest:
        raise RuntimeError('trace changed during summary')
    result.update(trace=str(args.trace.resolve()), trace_sha256=digest, route=settings.get('scenario'),
                  background_tm_trace=settings.get('background_tm_trace'))
    with args.output.open('x', encoding='utf-8') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print(json.dumps({key: result[key] for key in ('route', 'background_tm_trace', 'counts',
          'calls_by_method', 'actor_ids', 'unmatched_begin_ids', 'unmatched_end_ids')}, indent=2))


if __name__ == '__main__':
    main()
