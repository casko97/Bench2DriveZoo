#!/usr/bin/env python3
"""Compare scenario-tree samples from two replays of the same source run."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_scenario_evolution import compare_replay_scenario_series
from feedback_pipeline.benchmark_trace_compare import read_trace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--left-trace', type=Path, required=True)
    parser.add_argument('--right-trace', type=Path, required=True)
    parser.add_argument('--source-trace', type=Path, required=True)
    parser.add_argument('--start', type=int, required=True)
    parser.add_argument('--end', type=int, required=True)
    parser.add_argument('--stride', type=int, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    left, _, left_settings = read_trace(args.left_trace)
    right, _, right_settings = read_trace(args.right_trace)
    report = compare_replay_scenario_series(left, left_settings, right, right_settings,
                                            start=args.start, end=args.end, stride=args.stride)
    if hashlib.sha256(args.source_trace.read_bytes()).hexdigest() != report['source_trace_sha256']:
        raise ValueError('replay source trace digest mismatch')
    report['left_trace'] = str(args.left_trace)
    report['right_trace'] = str(args.right_trace)
    with args.output.open('x', encoding='utf-8') as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print(json.dumps({'samples': len(report['comparisons']),
                      'frames_with_observed_differences': report['frames_with_observed_differences'],
                      'scenario_state_validated': False, 'output': str(args.output)}))


if __name__ == '__main__':
    main()
