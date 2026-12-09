#!/usr/bin/env python3
import argparse
import hashlib
import json
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_control_replay_audit import audit_control_replay
from feedback_pipeline.benchmark_replay_background_compare import compare_replay_background
from feedback_pipeline.benchmark_trace_compare import read_trace

parser = argparse.ArgumentParser(description='Compare observed background calls in a recorded-control replay.')
parser.add_argument('source_trace', type=Path)
parser.add_argument('target_trace', type=Path)
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()
digest = hashlib.sha256(args.source_trace.read_bytes()).hexdigest()
sr, sf, ss = read_trace(args.source_trace)
tr, tf, ts = read_trace(args.target_trace)
for settings in (ss, ts):
    if settings.get('background_tm_trace') is not True or settings.get('background_speed_trace') is not True:
        raise ValueError('both traces must observe background TM and speed calls')
if ss.get('background_speed_source_sha256') != ts.get('background_speed_source_sha256') or not ss.get('background_speed_source_sha256'):
    raise ValueError('background speed implementation differs or is unknown')
audit = audit_control_replay(sr, sf, ss, tr, tf, ts, digest)
report = compare_replay_background(sr, tr, audit)
with args.output.open('x', encoding='utf-8') as stream:
    json.dump(report, stream, indent=2, allow_nan=False)
    stream.write('\n')
print(json.dumps({'frames': report['frames'], 'streams': report['streams'],
                  'scenario_state_validated': False, 'output': str(args.output)}))
