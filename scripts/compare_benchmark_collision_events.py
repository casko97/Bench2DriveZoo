#!/usr/bin/env python3
"""Compare collision log rows against a verified recorded-control mapping."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_collision_replay_compare import compare_collision_events
from feedback_pipeline.benchmark_control_replay_audit import audit_control_replay
from feedback_pipeline.benchmark_trace_compare import read_trace


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ('source-trace', 'target-trace', 'source-events', 'target-events', 'output'):
        p.add_argument('--' + arg, required=True, type=Path)
    p.add_argument('--location-tolerance-m', type=float, default=.1)
    args = p.parse_args()
    def digest(path):
        return hashlib.sha256(path.read_bytes()).hexdigest()
    source_sha, target_sha = digest(args.source_trace), digest(args.target_trace)
    source_records, source_frames, source_settings = read_trace(args.source_trace)
    target_records, target_frames, target_settings = read_trace(args.target_trace)
    audit = audit_control_replay(source_records, source_frames, source_settings,
                                 target_records, target_frames, target_settings, source_sha)
    if not audit['control_stream_complete'] or audit['control_errors']:
        raise ValueError('recorded-control audit failed')
    def read_events(path):
        raw = path.read_bytes()
        return [json.loads(line) for line in raw.splitlines()], hashlib.sha256(raw).hexdigest()
    source_events, source_events_sha = read_events(args.source_events)
    target_events, target_events_sha = read_events(args.target_events)
    markers = [row for row in target_records if row.get('kind') == 'replayed_control']
    report = compare_collision_events(source_events, target_events, markers,
                                      location_tolerance_m=args.location_tolerance_m)
    if digest(args.source_trace) != source_sha or digest(args.target_trace) != target_sha:
        raise ValueError('trace changed while reading')
    report.update(source_trace_sha256=source_sha, target_trace_sha256=target_sha,
                  source_events_sha256=source_events_sha, target_events_sha256=target_events_sha,
                  audited_controls=audit['markers'], training_ready=False)
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({key: report[key] for key in ('observed_collisions_match', 'source_collision_rows',
                                                   'target_collision_rows', 'differences')}))


if __name__ == '__main__':
    main()
