#!/usr/bin/env python3
"""Compare observed background calls before a diagnostic PDM handoff."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_replay_background_compare import _pairs
from feedback_pipeline.benchmark_trace_compare import read_trace


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ('source-trace', 'target-trace', 'output'):
        p.add_argument('--' + arg, required=True, type=Path)
    args = p.parse_args()
    digest = hashlib.sha256(args.source_trace.read_bytes()).hexdigest()
    source, _, _ = read_trace(args.source_trace)
    target, _, settings = read_trace(args.target_trace)
    if settings.get('control_replay_source_sha256') != digest:
        raise ValueError('replay source mismatch')
    starts = [r for r in target if r['kind'] == 'diagnostic_pdm_start']
    prefix = [r for r in target if r['kind'] == 'replayed_control']
    if (len(starts) != 1 or starts[0].get('training_ready') is not False or not prefix or
            prefix[0]['source_frame'] != settings.get('control_replay_source_first_frame') or
            prefix[-1]['source_frame'] + 1 != starts[0]['source_frame'] or
            prefix[-1]['frame'] + 1 != starts[0]['frame'] or
            any(b['source_frame'] != a['source_frame'] + 1 or b['frame'] != a['frame'] + 1
                for a, b in zip(prefix, prefix[1:])) or
            any(r.get('source_trace_sha256') != digest for r in prefix)):
        raise ValueError('diagnostic control prefix is incomplete')
    source_commands = {r['frame']: r for r in source if r['kind'] == 'submitted_control'}
    target_commands = {r['frame']: r for r in target if r['kind'] == 'submitted_control'}
    for marker in prefix:
        if source_commands[marker['source_frame']]['submitted_command'] != target_commands[marker['frame']]['submitted_command']:
            raise ValueError('replayed control differs')
    streams = {}
    for kind in ('background_speed', 'background_tm'):
        a, b = _pairs(source, kind), _pairs(target, kind)
        differences = []
        source_count = target_count = 0
        for marker in prefix:
            left, right = a.get(marker['source_frame'], []), b.get(marker['frame'], [])
            source_count += len(left)
            target_count += len(right)
            if left != right:
                differences.append({'source_frame': marker['source_frame'], 'target_frame': marker['frame'],
                                    'source': left, 'target': right})
        streams[kind] = {'source_calls': source_count, 'target_calls': target_count,
                         'differing_frames': len(differences), 'first_difference': differences[0] if differences else None}
    report = {'scope': 'observed background calls during recorded-control prefix only', 'training_ready': False,
              'source_trace_sha256': digest, 'target_trace_sha256': hashlib.sha256(args.target_trace.read_bytes()).hexdigest(),
              'prefix_controls': len(prefix), 'source_frame_range': [prefix[0]['source_frame'], prefix[-1]['source_frame']],
              'handoff_source_frame': starts[0]['source_frame'], 'streams': streams,
              'limitations': ['observed calls cover selected methods only, not complete scenario or TM state',
                  'actor IDs are episode-local and not proof of identity',
                  'worker execution and frame reads are not atomic',
                  'handoff and PDM continuation are outside the compared prefix',
                  'matching calls do not validate or restore hidden scenario state']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'prefix_controls': len(prefix), 'streams': streams, 'training_ready': False}))


if __name__ == '__main__':
    main()
