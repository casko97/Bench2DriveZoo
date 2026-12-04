#!/usr/bin/env python3
"""Run the current ScenarioRunner speed method on complete recorded snapshots."""
import argparse
import hashlib
import inspect
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from srunner.scenarios.background_activity import BackgroundBehavior
from feedback_pipeline.benchmark_background_speed_compare import compare_speed_trace
from feedback_pipeline.benchmark_trace_compare import read_trace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    digest = hashlib.sha256(args.trace.read_bytes()).hexdigest()
    records, _, settings = read_trace(args.trace)
    source = hashlib.sha256(inspect.getsource(BackgroundBehavior._set_actors_speed).encode()).hexdigest()
    if not settings.get('background_speed_trace') or not settings.get('background_tm_trace'):
        raise ValueError('speed and TM tracing were not both recorded as enabled')
    if settings.get('background_speed_source_sha256') != source:
        raise ValueError('current speed method does not match recorded source')
    result = compare_speed_trace(records, BackgroundBehavior, source)
    if not result['boundaries']:
        raise ValueError('no speed boundaries recorded')
    if hashlib.sha256(args.trace.read_bytes()).hexdigest() != digest:
        raise RuntimeError('trace changed during comparison')
    result.update(trace=str(args.trace.resolve()), trace_sha256=digest, source_sha256=source,
                  route=settings.get('scenario'))
    with args.output.open('x', encoding='utf-8') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print(json.dumps({key: result[key] for key in ('route', 'boundaries', 'commands_compared',
                                                    'mismatched_boundaries', 'method_errors')}, indent=2))


if __name__ == '__main__':
    main()
