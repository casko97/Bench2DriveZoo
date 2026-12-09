#!/usr/bin/env python3
"""Compare a retained non-event benchmark tree sample with a control replay."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_scenario_inventory_compare import compare_scenario_inventories
from feedback_pipeline.benchmark_trace_compare import read_trace

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--source-inventory', required=True, type=Path)
parser.add_argument('--source-trace', required=True, type=Path)
parser.add_argument('--target-trace', required=True, type=Path)
parser.add_argument('--output', required=True, type=Path)
args = parser.parse_args()
raw = args.source_inventory.read_bytes()
envelope = json.loads(raw)
if envelope.get('schema') != 'feedback-rolling-checkpoint-preflight-v1' or envelope.get('checkpoint_capture_allowed') is not False:
    raise ValueError('unsupported source inventory')
source_frame = envelope['candidate_frame']
source_records, source_frames, _ = read_trace(args.source_trace)
world = [row for row in source_frames if row['frame'] == source_frame]
if len(world) != 1 or abs(world[0]['elapsed_seconds'] - envelope['candidate_time_seconds']) > 1e-6:
    raise ValueError('source sample frame and time do not match trace')
digest = hashlib.sha256(args.source_trace.read_bytes()).hexdigest()
records, _, settings = read_trace(args.target_trace)
if settings.get('control_replay_source_sha256') != digest:
    raise ValueError('target replay source digest mismatch')
rows = [r for r in records if r.get('kind') == 'replay_scenario_tree' and r.get('source_frame') == source_frame]
markers = [r for r in records if r.get('kind') == 'replayed_control' and r.get('source_frame') == source_frame]
if len(rows) != 1 or len(markers) != 1 or rows[0]['frame'] != markers[0]['frame']:
    raise ValueError('target sample or replay marker is missing or ambiguous')
report = compare_scenario_inventories(envelope['scenario_tree_inventory'], rows[0]['inventory'])
report.update(source_frame=source_frame, target_frame=rows[0]['frame'], event_bound=False,
              source_inventory_sha256=hashlib.sha256(raw).hexdigest(), source_trace_sha256=digest)
report['limitations'].append('retained non-event sample is not cryptographically linked to its source trace')
with args.output.open('x', encoding='utf-8') as stream:
    json.dump(report, stream, indent=2, allow_nan=False)
    stream.write('\n')
print(json.dumps({'observed_fields_match': report['observed_fields_match'], 'differences': report['differences'],
                  'partial_nodes': report['partially_observed_node_paths'], 'event_bound': False,
                  'scenario_state_validated': False, 'output': str(args.output)}))
