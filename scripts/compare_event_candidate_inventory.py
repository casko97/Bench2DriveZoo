#!/usr/bin/env python3
"""Compare a trigger-bound inventory, including from an incomplete window.

This is diagnostic only: a matching partial inventory does not accept a window
or establish that the scenario can be restored.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_scenario_inventory_compare import compare_scenario_inventories
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore
from feedback_pipeline.preflight_candidate_reports import load_retained_candidate
from feedback_pipeline.benchmark_event_source_bundle import collection_run_link, validate_stored_collection_run

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--feedback-data', required=True, type=Path)
parser.add_argument('--anchor', required=True)
parser.add_argument('--candidate-frame', type=int,
                    help='compare a retained diagnostic candidate rather than the stored anchor')
parser.add_argument('--source-trace', required=True, type=Path)
parser.add_argument('--target-trace', required=True, type=Path)
parser.add_argument('--output', required=True, type=Path)
args = parser.parse_args()

with ReadOnlyFeedbackStore(args.feedback_data) as store:
    anchor = store.get(args.anchor)
    trigger = store.get(anchor.trigger_id)
    if args.candidate_frame is None:
        frame = store.get(anchor.frame_id)
        raw = store.read_artifact(trigger.artifacts['checkpoint_preflight'])
        envelope = json.loads(raw)
    else:
        frame, raw, envelope = load_retained_candidate(store, trigger, args.candidate_frame)
    if (anchor.kind != 'anchor' or trigger.kind != 'trigger' or frame.kind != 'frame' or
            frame.run_id != trigger.run_id or
            envelope.get('candidate_frame') != frame.frame_number or
            abs(envelope['candidate_time_seconds'] - frame.simulation_time_seconds) > 1e-6):
        raise ValueError('trigger, anchor, frame and verified preflight do not match')

digest = hashlib.sha256(args.source_trace.read_bytes()).hexdigest()
source_records, source_frames, source_settings = read_trace(args.source_trace)
if hashlib.sha256(args.source_trace.read_bytes()).hexdigest() != digest:
    raise ValueError('source trace changed while reading')
run_link = collection_run_link(source_records, source_settings, trigger.run_id)
if run_link['status'] == 'verified':
    with ReadOnlyFeedbackStore(args.feedback_data) as store:
        validate_stored_collection_run(run_link, source_settings, store.get(trigger.run_id))
source = [row for row in source_frames if row['frame'] == frame.frame_number]
if len(source) != 1 or abs(source[0]['elapsed_seconds'] - frame.simulation_time_seconds) > 1e-6:
    raise ValueError('candidate frame and source trace do not match')
commands = [row for row in source_records if row.get('kind') == 'submitted_control' and row.get('frame') == frame.frame_number]
if (len(commands) != 1 or
        commands[0].get('submitted_command') != frame.policy_context.get('benchmark_submitted_command') or
        commands[0].get('policy_command') != frame.policy_context.get('policy_command')):
    raise ValueError('candidate commands and source trace do not match')
records, _, settings = read_trace(args.target_trace)
if settings.get('control_replay_source_sha256') != digest:
    raise ValueError('target replay source digest mismatch')
rows = [r for r in records if r.get('kind') == 'replay_scenario_tree' and r.get('source_frame') == frame.frame_number]
markers = [r for r in records if r.get('kind') == 'replayed_control' and r.get('source_frame') == frame.frame_number]
handoffs = [r for r in records if r.get('kind') == 'diagnostic_pdm_start' and
            r.get('source_frame') == frame.frame_number and r.get('training_ready') is False]
alignment = markers + handoffs
if len(rows) != 1 or len(alignment) != 1 or rows[0]['frame'] != alignment[0]['frame']:
    raise ValueError('target inventory or replay marker is missing or ambiguous')
report = compare_scenario_inventories(envelope['scenario_tree_inventory'], rows[0]['inventory'])
report.update(source_frame=frame.frame_number, target_frame=rows[0]['frame'], event_bound=True,
              selected_retained_candidate=(args.candidate_frame is not None),
              trace_run_link=run_link['status'],
              alignment_marker_kind=alignment[0]['kind'],
              trigger_id=trigger.id, anchor_id=anchor.id, source_trace_sha256=digest,
              source_inventory_sha256=hashlib.sha256(raw).hexdigest())
report['limitations'].append('diagnostic comparison does not establish event window completeness or replay support')
if run_link['status'] == 'legacy_unbound':
    report['limitations'].append('legacy source trace and event are associated by frame, time and commands; no run binding was recorded')
else:
    report['limitations'].append('same-run trace binding is not an authenticity proof or complete replay journal')
with args.output.open('x', encoding='utf-8') as stream:
    json.dump(report, stream, indent=2, allow_nan=False)
    stream.write('\n')
print(json.dumps({'observed_fields_match': report['observed_fields_match'], 'differences': report['differences'],
                  'partial_nodes': report['partially_observed_node_paths'], 'event_bound': True,
                  'scenario_state_validated': False, 'output': str(args.output)}))
