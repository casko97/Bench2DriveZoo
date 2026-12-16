#!/usr/bin/env python3
"""Project a selected observed failed batch; never claim benchmark replayability."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_failed_spawn_batch import project_failed_spawn_batch
from feedback_pipeline.benchmark_trace_compare import read_trace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trace', required=True, type=Path)
    parser.add_argument('--call-id', required=True, type=int)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    digest = hashlib.sha256(args.trace.read_bytes()).hexdigest()
    records, _, _ = read_trace(args.trace)
    if hashlib.sha256(args.trace.read_bytes()).hexdigest() != digest:
        raise ValueError('trace changed while reading')
    begins = [r for r in records if r.get('kind') == 'batch_rpc_begin' and r.get('call_id') == args.call_id]
    ends = [r for r in records if r.get('kind') == 'batch_rpc_end' and r.get('call_id') == args.call_id]
    if len(begins) != 1 or len(ends) != 1:
        raise ValueError('batch call is missing or ambiguous')
    plan = project_failed_spawn_batch(begins[0], ends[0])
    result = {'schema': 'benchmark-observed-failed-spawn-batch-envelope-v1',
              'source_trace_sha256': digest, 'plan': plan, 'training_ready': False,
              'limitations': ['frame labels bracket Python observations, not atomic server state',
                              'source context and unobserved operations are not reconstructed',
                              'the original failed batch may have advanced random or TM state',
                              'not a complete benchmark journal or checkpoint']}
    with args.output.open('x') as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'source_frame': plan['source_frame'], 'commands': len(plan['commands']),
                      'training_ready': False, 'output': str(args.output)}))


if __name__ == '__main__':
    main()
