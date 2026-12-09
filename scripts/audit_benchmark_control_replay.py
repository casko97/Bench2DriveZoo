#!/usr/bin/env python3
import argparse
import hashlib
import json
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_control_replay_audit import audit_control_replay
from feedback_pipeline.benchmark_trace_compare import read_trace

parser = argparse.ArgumentParser(description='Audit a fresh benchmark recorded-control replay.')
parser.add_argument('source_trace', type=Path)
parser.add_argument('target_trace', type=Path)
parser.add_argument('--output', required=True, type=Path)
args = parser.parse_args()
digest = hashlib.sha256(args.source_trace.read_bytes()).hexdigest()
sr, sf, ss = read_trace(args.source_trace)
tr, tf, ts = read_trace(args.target_trace)
report = audit_control_replay(sr, sf, ss, tr, tf, ts, digest)
with args.output.open('x', encoding='utf-8') as stream:
    json.dump(report, stream, indent=2, allow_nan=False)
    stream.write('\n')
print(json.dumps({'control_stream_complete': report['control_stream_complete'],
                  'control_errors': report['control_errors'],
                  'earliest_observed_difference_offset': report['earliest_observed_difference_offset'],
                  'earliest_categories': report['earliest_categories'], 'output': str(args.output)}))
sys.exit(0 if report['control_stream_complete'] and not report['control_errors'] else 1)
