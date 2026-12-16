#!/usr/bin/env python3
"""Check a closed benchmark trace's collection-run link without needing an event."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_event_source_bundle import collection_run_link, validate_stored_collection_run
from feedback_pipeline.benchmark_submitted_control_audit import audit_submitted_controls
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--trace', type=Path, required=True)
    p.add_argument('--feedback-data', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    digest = hashlib.sha256(args.trace.read_bytes()).hexdigest()
    records, frames, settings = read_trace(args.trace)
    if hashlib.sha256(args.trace.read_bytes()).hexdigest() != digest:
        raise ValueError('trace changed while reading')
    bindings = [r for r in records if r['kind'] == 'feedback_collection_run']
    if len(bindings) != 1 or not isinstance(bindings[0].get('run_id'), str):
        raise ValueError('expected one collection run binding')
    with ReadOnlyFeedbackStore(args.feedback_data) as store:
        run = store.get(bindings[0]['run_id'])
        link = collection_run_link(records, settings, run.id)
        validate_stored_collection_run(link, settings, run)
    controls = audit_submitted_controls(records, frames)
    report = {'scope': 'closed trace and stored collection run; no event or reconstruction validation',
              'training_ready': False, 'trace_sha256': digest, 'trace_run_link': link,
              'first_frame': frames[0]['frame'], 'last_frame': frames[-1]['frame'],
              'frames': len(frames), 'submitted_control_audit': controls,
              'limitations': ['no event window is checked by this command',
                  'same-run metadata association is not a cryptographic authenticity proof',
                  'scenario and hidden simulator state remain unvalidated']}
    with args.output.open('x') as out:
        json.dump(report, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'trace_run_link': link['status'], 'frames': len(frames),
                      'submitted_controls_valid': controls['valid'], 'training_ready': False}))


if __name__ == '__main__':
    main()
