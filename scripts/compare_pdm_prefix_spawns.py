#!/usr/bin/env python3
"""Compare observed provider single spawns before a diagnostic PDM handoff."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_spawn_prefix_compare import compare_batch_prefix, compare_spawn_prefix
from feedback_pipeline.benchmark_trace_compare import read_trace


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ('source-trace', 'target-trace', 'output'):
        p.add_argument('--' + arg, required=True, type=Path)
    args = p.parse_args()
    source_digest = hashlib.sha256(args.source_trace.read_bytes()).hexdigest()
    source, _, ss = read_trace(args.source_trace)
    target, _, ts = read_trace(args.target_trace)
    if (ts.get('control_replay_source_sha256') != source_digest or
            any(s.get('spawn_recipe_trace') is not True for s in (ss, ts))):
        raise ValueError('replay source or spawn tracing configuration mismatch')
    prefix = [r for r in target if r['kind'] == 'replayed_control']
    handoff = [r for r in target if r['kind'] == 'diagnostic_pdm_start']
    if (not prefix or len(handoff) != 1 or handoff[0].get('training_ready') is not False or
            prefix[0]['source_frame'] != ts.get('control_replay_source_first_frame') or
            prefix[-1]['source_frame'] + 1 != handoff[0]['source_frame'] or
            prefix[-1]['frame'] + 1 != handoff[0]['frame'] or
            any(r.get('source_trace_sha256') != source_digest for r in prefix) or
            any(b['source_frame'] != a['source_frame']+1 or b['frame'] != a['frame']+1
                for a, b in zip(prefix, prefix[1:]))):
        raise ValueError('invalid recorded-control prefix')
    a = {r['frame']: r['submitted_command'] for r in source if r['kind'] == 'submitted_control'}
    b = {r['frame']: r['submitted_command'] for r in target if r['kind'] == 'submitted_control'}
    if any(a[r['source_frame']] != b[r['frame']] for r in prefix):
        raise ValueError('recorded-control prefix differs')
    result = compare_spawn_prefix(source, target, prefix[0]['source_frame'], prefix[0]['frame'],
                                  prefix[-1]['source_frame'], prefix[-1]['frame'])
    if any(s.get('batch_rpc_trace') is not True for s in (ss, ts)):
        raise ValueError('batch RPC tracing is required for this comparison')
    result['observed_nonempty_batches'] = compare_batch_prefix(source, target, prefix[0]['source_frame'], prefix[0]['frame'],
                                                               prefix[-1]['source_frame'], prefix[-1]['frame'])
    result.update(source_trace_sha256=source_digest, target_trace_sha256=hashlib.sha256(args.target_trace.read_bytes()).hexdigest(),
                  prefix_controls=len(prefix), source_frame_range=[prefix[0]['source_frame'], prefix[-1]['source_frame']])
    with args.output.open('x') as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({k: result[k] for k in ('source_single_calls', 'target_single_calls',
          'source_issues', 'target_issues', 'differences', 'source_observed_dynamic_actor_coverage',
          'observed_nonempty_batches')}))


if __name__ == '__main__':
    main()
