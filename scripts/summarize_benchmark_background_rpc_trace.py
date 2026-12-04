#!/usr/bin/env python3
"""Summarize background RPC observations from a complete benchmark trace."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_background_rpc_summary import summarize_background_rpc
from feedback_pipeline.benchmark_trace_compare import read_trace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    before = hashlib.sha256(args.trace.read_bytes()).hexdigest()
    records, _, settings = read_trace(args.trace)
    result = summarize_background_rpc(records)
    if hashlib.sha256(args.trace.read_bytes()).hexdigest() != before:
        raise RuntimeError('trace changed during summary')
    result.update(trace=str(args.trace.resolve()), trace_sha256=before, route=settings.get('scenario'),
                  background_rpc_trace=settings.get('background_rpc_trace'),
                  recorded_source_sha256=settings.get('background_rpc_source_sha256'))
    with args.output.open('x', encoding='utf-8') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print(json.dumps({key: result[key] for key in ('scope', 'route', 'background_rpc_trace', 'counts',
                                                    'unmatched_begin_ids', 'unmatched_end_ids')}, indent=2))


if __name__ == '__main__':
    main()
