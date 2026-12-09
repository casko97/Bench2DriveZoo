#!/usr/bin/env python3
"""Export aligned real-event source observations; never claim replay support."""
import argparse
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_event_source_bundle import build_event_source_bundle
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.benchmark_window_audit import audit_benchmark_window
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
    report = audit_benchmark_window(store, args.anchor, verify_artifacts=True)
    if not report['consecutive'] or not report['artifact_digests_verified'] or not report['preflight_candidate_matches_anchor']:
        raise ValueError('event window or candidate validation failed')
    anchor = store.get(args.anchor)
    trigger = store.get(anchor.trigger_id)
    window = store.get(report['window_id'])
    frames = [store.get(frame_id) for frame_id in window.frame_ids]
    preflight = json.loads(store.read_artifact(trigger.artifacts['checkpoint_preflight']))
    bundle = build_event_source_bundle(records, world_frames, settings, anchor, trigger, window,
                                       frames, preflight, trace_digest)
    bundle['window_records'] = [asdict(frame) for frame in frames]
    bundle['anchor_record'] = asdict(anchor)
    bundle['trigger_record'] = asdict(trigger)
    bundle['window_record'] = asdict(window)
with args.output.open('x', encoding='utf-8') as stream:
    json.dump(bundle, stream, sort_keys=True, allow_nan=False, separators=(',', ':'))
    stream.write('\n')
print(json.dumps({'output': str(args.output), 'candidate_frame': bundle['candidate_frame'],
                  'trigger_frame': bundle['trigger_frame'], 'ticks': len(bundle['ticks']),
                  'replayable': bundle['replayable']}))
