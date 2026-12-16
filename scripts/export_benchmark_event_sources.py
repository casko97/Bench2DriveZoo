#!/usr/bin/env python3
"""Export all verifiable event sources from one closed benchmark trace."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_event_source_bundle import (load_event_source_bundle, collection_run_link,
                                                               validate_stored_collection_run)
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore
from feedback_pipeline.store import IntegrityError
from feedback_pipeline.event_source_readiness import assess_reconstruction_inputs


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--trace', required=True, type=Path)
    p.add_argument('--feedback-data', required=True, type=Path)
    p.add_argument('--output-dir', required=True, type=Path)
    p.add_argument('--allow-legacy-unbound', action='store_true',
                   help='include diagnostic bundles without a recorded run binding')
    p.add_argument('--fail-on-rejection', action='store_true',
                   help='return a nonzero status if any matching anchor is rejected')
    args = p.parse_args()
    digest = sha(args.trace.read_bytes())
    records, frames, settings = read_trace(args.trace)
    if sha(args.trace.read_bytes()) != digest:
        raise ValueError('trace changed while reading')
    bindings = [r for r in records if r.get('kind') == 'feedback_collection_run']
    if not bindings and not args.allow_legacy_unbound:
        raise ValueError('trace lacks a collection run binding; opt in explicitly to legacy diagnostics')
    if len(bindings) > 1:
        raise ValueError('multiple trace collection run bindings')
    results = []
    with ReadOnlyFeedbackStore(args.feedback_data) as store:
        if bindings:
            run_id = bindings[0].get('run_id')
            link = collection_run_link(records, settings, run_id)
            validate_stored_collection_run(link, settings, store.get(run_id))
        args.output_dir.mkdir(parents=True, exist_ok=False)
        for ident in store.list_ids('anchor'):
            try:
                anchor = store.get(ident, verify_artifacts=False)
                trigger = store.get(anchor.trigger_id, verify_artifacts=False)
                if bindings and trigger.run_id != bindings[0].get('run_id'):
                    continue
                bundle = load_event_source_bundle(store, ident, records, frames, settings, digest)
                link = bundle['trace_run_link']['status']
                if link != 'verified' and not args.allow_legacy_unbound:
                    raise ValueError('event lacks a verified run binding')
                name = 'event_' + sha(ident.encode()) + '.json'
                raw = (json.dumps(bundle, sort_keys=True, allow_nan=False, separators=(',', ':')) + '\n').encode()
                with (args.output_dir / name).open('xb') as out:
                    out.write(raw)
                results.append({'anchor_id': ident, 'status': 'exported', 'file': name, 'sha256': sha(raw),
                                'candidate_frame': bundle['candidate_frame'], 'trigger_frame': bundle['trigger_frame'],
                                'trace_run_link': link, 'replayable': False,
                                'diagnostic_reconstruction_inputs': assess_reconstruction_inputs(bundle)})
            except (ValueError, KeyError, OSError, IntegrityError) as exc:
                results.append({'anchor_id': ident, 'status': 'rejected',
                                'reason': '{}: {}'.format(type(exc).__name__, exc)})
    if sha(args.trace.read_bytes()) != digest:
        raise ValueError('trace changed during event export; batch manifest was not published')
    manifest = {'schema': 'feedback-benchmark-event-source-batch-v1', 'training_ready': False,
                'trace_sha256': digest, 'allow_legacy_unbound': args.allow_legacy_unbound,
                'events': results, 'replayable': False,
                'limitations': ['event bundles contain observations, not a complete replay journal',
                    'feedback artifacts remain in the separately retained store',
                    'unobserved simulator and scenario state is not reconstructed']}
    with (args.output_dir / 'manifest.json').open('x') as out:
        json.dump(manifest, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'exported': sum(r['status'] == 'exported' for r in results),
                      'rejected': sum(r['status'] == 'rejected' for r in results),
                      'replayable': False, 'output_dir': str(args.output_dir)}))
    return int(args.fail_on_rejection and any(r['status'] == 'rejected' for r in results))


if __name__ == '__main__':
    sys.exit(main())
