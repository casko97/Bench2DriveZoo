#!/usr/bin/env python3
import argparse
import hashlib
import json
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_scenario_inventory_compare import compare_scenario_inventories
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore

parser = argparse.ArgumentParser(description='Compare sampled source and replay scenario tree inventories.')
parser.add_argument('--source-bundle', required=True, type=Path)
parser.add_argument('--source-trace', required=True, type=Path)
parser.add_argument('--feedback-data', required=True, type=Path)
parser.add_argument('--target-trace', required=True, type=Path)
parser.add_argument('--output', required=True, type=Path)
args = parser.parse_args()
bundle = json.loads(args.source_bundle.read_text())
digest = hashlib.sha256(args.source_trace.read_bytes()).hexdigest()
if bundle.get('schema') != 'feedback-benchmark-event-source-v1' or bundle.get('trace_sha256') != digest:
    raise ValueError('source bundle or trace digest mismatch')
with ReadOnlyFeedbackStore(args.feedback_data) as store:
    trigger = store.get(bundle['trigger_id'])
    report = json.loads(store.read_artifact(trigger.artifacts['checkpoint_preflight']))
    if report != bundle['preflight'] or report.get('candidate_frame') != bundle['candidate_frame']:
        raise ValueError('bundle preflight differs from the verified feedback artifact')
source = report['scenario_tree_inventory']
records, _, settings = read_trace(args.target_trace)
if settings.get('control_replay_source_sha256') != digest:
    raise ValueError('target replay source digest mismatch')
rows = [r for r in records if r.get('kind') == 'replay_scenario_tree' and r.get('source_frame') == bundle['candidate_frame']]
if len(rows) != 1:
    raise ValueError('target candidate inventory is missing or ambiguous')
markers = [r for r in records if r.get('kind') == 'replayed_control' and r.get('source_frame') == bundle['candidate_frame']]
if len(markers) != 1 or markers[0].get('frame') != rows[0].get('frame'):
    raise ValueError('target inventory is not aligned with replay marker')
report = compare_scenario_inventories(source, rows[0]['inventory'])
report.update(source_frame=bundle['candidate_frame'], target_frame=rows[0]['frame'])
with args.output.open('x', encoding='utf-8') as stream:
    json.dump(report, stream, indent=2, allow_nan=False)
    stream.write('\n')
print(json.dumps({'observed_fields_match': report['observed_fields_match'], 'differences': report['differences'],
                  'unobserved_node_count': len(report['unobserved_nodes']), 'scenario_state_validated': False,
                  'output': str(args.output)}))
