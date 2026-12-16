#!/usr/bin/env python3
"""Summarize observed operations before a candidate in an event source bundle."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_lifecycle_audit import audit_lifecycle
from feedback_pipeline.benchmark_submitted_control_audit import audit_submitted_control_prefix
from feedback_pipeline.benchmark_trace_compare import read_trace


def audit_spans(records, candidate):
    """Report observed wrapper intervals, without attributing world ticks."""
    spans, issues = [], []
    for kind in ('spawn_recipe', 'batch_rpc'):
        begins = [row for row in records if row.get('kind') == kind + '_begin' and
                  type(row.get('frame')) is int and row['frame'] <= candidate]
        for begin in begins:
            ends = [row for row in records if row.get('kind') == kind + '_end' and
                    row.get('call_id') == begin.get('call_id')]
            if len(ends) != 1 or type(ends[0].get('frame')) is not int:
                issues.append({'kind': kind, 'call_id': begin.get('call_id'),
                               'reason': 'missing or ambiguous framed end'})
                continue
            end = ends[0]
            request = begin.get('request', {})
            tick = request.get('tick') if kind == 'spawn_recipe' and isinstance(request, dict) else begin.get('do_tick')
            spans.append({'kind': kind, 'call_id': begin.get('call_id'), 'begin_frame': begin['frame'],
                          'end_frame': end['frame'], 'begin_sequence': begin['sequence'],
                          'end_sequence': end['sequence'], 'requested_tick': tick,
                          'crosses_candidate': begin['frame'] <= candidate < end['frame']})
    spans.sort(key=lambda row: row['begin_sequence'])
    if any(row['end_sequence'] <= row['begin_sequence'] or row['end_frame'] < row['begin_frame'] for row in spans):
        raise ValueError('invalid observed operation span')
    return [row for row in spans if row['end_frame'] != row['begin_frame']], issues


def audit_actor_mutations(records, candidate):
    begins = [r for r in records if r.get('kind') == 'actor_mutation_begin' and
              type(r.get('frame')) is int and r['frame'] <= candidate]
    ends = [r for r in records if r.get('kind') == 'actor_mutation_end']
    counts, issues, crossing = Counter(), [], []
    if (len({r.get('call_id') for r in begins}) != len(begins) or
            any(type(r.get('call_id')) is not int or type(r.get('actor_id')) is not int or
                type(r.get('sequence')) is not int or r.get('method') not in
                ('set_transform', 'set_simulate_physics', 'set_target_angular_velocity') for r in begins)):
        raise ValueError('invalid or duplicate actor mutation begin')
    for begin in begins:
        counts[begin.get('method')] += 1
        matches = [r for r in ends if r.get('call_id') == begin.get('call_id')]
        if (len(matches) != 1 or matches[0].get('method') != begin.get('method') or
                matches[0].get('actor_id') != begin.get('actor_id') or
                type(matches[0].get('frame')) is not int or
                type(matches[0].get('sequence')) is not int or matches[0]['sequence'] <= begin['sequence'] or
                matches[0]['frame'] < begin['frame']):
            issues.append({'call_id': begin.get('call_id'), 'reason': 'missing or inconsistent end'})
            continue
        end = matches[0]
        if end.get('error') is not None:
            issues.append({'call_id': begin.get('call_id'), 'reason': 'call reported an exception'})
        if end['frame'] > candidate:
            crossing.append(begin.get('call_id'))
    return {'method_counts': dict(sorted(counts.items())), 'issues': issues, 'crossing_candidate': crossing,
            'scope': 'observed Python calls only; begin/end frames do not locate server-side mutation'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-bundle', type=Path, required=True)
    parser.add_argument('--trace', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    bundle = json.loads(args.source_bundle.read_text())
    if bundle.get('schema') != 'feedback-benchmark-event-source-v1':
        raise ValueError('unsupported event source bundle')
    candidate = bundle.get('candidate_frame')
    if type(candidate) is not int:
        raise ValueError('missing candidate frame')
    if not (type(bundle.get('window_start_frame')) is int and
            type(bundle.get('trigger_frame')) is int and
            type(bundle.get('window_end_frame')) is int and
            bundle['window_start_frame'] <= candidate <= bundle['trigger_frame'] <= bundle['window_end_frame']):
        raise ValueError('candidate or trigger outside event window')
    digest = hashlib.sha256(args.trace.read_bytes()).hexdigest()
    if digest != bundle.get('trace_sha256'):
        raise ValueError('source trace digest differs from event bundle')
    records, frames, settings = read_trace(args.trace)
    if hashlib.sha256(args.trace.read_bytes()).hexdigest() != digest:
        raise ValueError('source trace changed during audit')
    selected_frames = [row for row in frames if row['frame'] <= candidate]
    selected = [row for row in records if type(row.get('frame')) is int and row['frame'] <= candidate]
    if not selected_frames or selected_frames[-1]['frame'] != candidate:
        raise ValueError('candidate missing from trace')
    controls = audit_submitted_control_prefix(records, frames, candidate)
    lifecycle = audit_lifecycle(selected, selected_frames, settings)
    counts = Counter(row.get('kind') for row in selected)
    tm_methods = Counter(row.get('method') for row in selected if row.get('kind') == 'background_tm_begin')
    batches = [row for row in selected if row.get('kind') == 'batch_rpc_begin']
    # These are observed wrapper spans, not atomic server-side operations.
    # Pair against the whole closed trace to expose calls crossing the candidate.
    advancing, span_issues = audit_spans(records, candidate)
    result = {'scope': 'observed pre-candidate prefix; not an executable replay journal',
              'training_ready': False, 'trace_sha256': digest, 'candidate_frame': candidate,
              'trigger_frame': bundle.get('trigger_frame'), 'bundle_claimed_trace_run_link': bundle.get('trace_run_link'),
              'submitted_control_audit': controls, 'operation_counts': dict(sorted(counts.items())),
              'background_tm_methods': dict(sorted(tm_methods.items())),
              'actor_mutation_observation_enabled': settings.get('actor_mutation_trace') is True,
              'actor_mutation_observations': audit_actor_mutations(records, candidate),
              'batch_calls': len(batches), 'nonempty_batches': sum(bool(row.get('commands')) for row in batches),
              'observed_frame_advancing_spans': advancing, 'span_issues': span_issues,
              'lifecycle': lifecycle,
              'limitations': ['event bundle provenance and its reported run link are not independently revalidated here',
                              'frame labels bracket Python observations, not atomic simulator mutations',
                              'frame advancement during a wrapper span does not prove which call advanced the world',
                              'only instrumented paths are counted; hidden state and missed RPCs remain unknown',
                              'this report does not reconstruct or validate scenario or simulator state']}
    with args.output.open('x', encoding='utf-8') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print(json.dumps({'candidate_frame': candidate, 'controls_valid': controls['valid'],
                      'observed_tm_calls': sum(tm_methods.values()), 'nonempty_batches': result['nonempty_batches'],
                      'frame_advancing_spans': len(advancing), 'replayable_journal': lifecycle['replayable_journal']}))


if __name__ == '__main__':
    main()
