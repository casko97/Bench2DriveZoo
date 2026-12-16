#!/usr/bin/env python3
"""Export aligned real-event source observations; never claim replay support."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_event_source_bundle import load_event_source_bundle
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--trace', required=True, type=Path)
parser.add_argument('--feedback-data', required=True, type=Path)
parser.add_argument('--anchor', required=True)
parser.add_argument('--output', required=True, type=Path)
args = parser.parse_args()
trace_digest = hashlib.sha256(args.trace.read_bytes()).hexdigest()
records, world_frames, settings = read_trace(args.trace)
if hashlib.sha256(args.trace.read_bytes()).hexdigest() != trace_digest:
    raise ValueError('trace changed while it was read')
with ReadOnlyFeedbackStore(args.feedback_data) as store:
    bundle = load_event_source_bundle(store, args.anchor, records, world_frames, settings, trace_digest)
with args.output.open('x', encoding='utf-8') as stream:
    json.dump(bundle, stream, sort_keys=True, allow_nan=False, separators=(',', ':'))
    stream.write('\n')
print(json.dumps({'output': str(args.output), 'candidate_frame': bundle['candidate_frame'],
                  'trigger_frame': bundle['trigger_frame'], 'ticks': len(bundle['ticks']),
                  'trace_run_link': bundle['trace_run_link']['status'], 'replayable': bundle['replayable']}))
