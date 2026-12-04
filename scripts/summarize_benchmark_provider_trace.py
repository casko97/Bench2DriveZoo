#!/usr/bin/env python3
"""Summarize provider calls in a complete benchmark trace and optionally compare throughput."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_provider_trace_summary import summarize_provider_trace, compare_provider_throughput
from feedback_pipeline.benchmark_trace_compare import read_trace


def load(path):
    before = hashlib.sha256(path.read_bytes()).hexdigest()
    records, frames, settings = read_trace(path)
    summary = summarize_provider_trace(records, frames, settings)
    if hashlib.sha256(path.read_bytes()).hexdigest() != before:
        raise RuntimeError('trace changed during summary')
    summary.update(trace=str(path.resolve()), trace_sha256=before)
    return summary, settings


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace', type=Path, help='trace with provider observations enabled')
    parser.add_argument('--control', type=Path, help='optional trace with provider observations disabled')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    enabled, enabled_settings = load(args.trace)
    report = {'enabled': enabled, 'control': None, 'comparison': None}
    if args.control:
        control, control_settings = load(args.control)
        report['control'] = control
        report['comparison'] = compare_provider_throughput(control, enabled, control_settings, enabled_settings)
    with args.output.open('x', encoding='utf-8') as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print(json.dumps({'method_counts': enabled['method_counts'], 'existing_single_spawn_trace': enabled['existing_single_spawn_trace'],
                      'frame_timing': enabled['frame_timing'],
                      'comparison': report['comparison']}, indent=2))


if __name__ == '__main__':
    main()
