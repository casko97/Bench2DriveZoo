import json
import sys
from types import SimpleNamespace

import pytest
from scripts import export_benchmark_event_sources as batch
from scripts.validate_feedback_event_source_routes import validate_routes


def test_batch_filters_run_and_records_rejections(tmp_path, monkeypatch):
    trace = tmp_path / 'trace'
    trace.write_text('closed trace')
    binding = {'kind': 'feedback_collection_run', 'run_id': 'run-a'}
    monkeypatch.setattr(batch, 'read_trace', lambda _: ([binding], [], {}))
    monkeypatch.setattr(batch, 'collection_run_link', lambda records, settings, run_id: {'status': 'verified'})
    monkeypatch.setattr(batch, 'validate_stored_collection_run', lambda link, settings, run: None)
    class Store:
        def __init__(self, path): pass
        def __enter__(self): return self
        def __exit__(self, *args): pass
        def list_ids(self, kind): return ['good', 'bad', 'other']
        def get(self, ident, verify_artifacts=False):
            if ident in ('good', 'bad', 'other'):
                return SimpleNamespace(trigger_id='trigger-' + ident)
            return SimpleNamespace(run_id='run-b' if ident == 'trigger-other' else 'run-a')
    monkeypatch.setattr(batch, 'ReadOnlyFeedbackStore', Store)
    def load(store, anchor, records, frames, settings, digest):
        if anchor == 'bad':
            raise ValueError('incomplete window')
        return {'trace_run_link': {'status': 'verified'}, 'candidate_frame': 20, 'trigger_frame': 30,
                'replayable': False}
    monkeypatch.setattr(batch, 'load_event_source_bundle', load)
    output = tmp_path / 'out'
    monkeypatch.setattr(sys, 'argv', ['export', '--trace', str(trace), '--feedback-data', str(tmp_path),
                                    '--output-dir', str(output), '--fail-on-rejection'])
    assert batch.main() == 1
    manifest = json.loads((output/'manifest.json').read_text())
    assert [(r['anchor_id'], r['status']) for r in manifest['events']] == [('good', 'exported'), ('bad', 'rejected')]
    assert not manifest['replayable'] and not manifest['training_ready']
    assert manifest['events'][0]['diagnostic_reconstruction_inputs']['status'] == 'ineligible'
    saved = output / manifest['events'][0]['file']
    assert json.loads(saved.read_text())['candidate_frame'] == 20
    with pytest.raises(FileExistsError):
        batch.main()


def test_batch_rejects_unbound_trace_without_opt_in(tmp_path, monkeypatch):
    trace = tmp_path / 'trace'
    trace.write_text('legacy trace')
    monkeypatch.setattr(batch, 'read_trace', lambda _: ([], [], {}))
    output = tmp_path / 'out'
    monkeypatch.setattr(sys, 'argv', ['export', '--trace', str(trace), '--feedback-data', str(tmp_path),
                                    '--output-dir', str(output)])
    with pytest.raises(ValueError, match='lacks a collection run binding'):
        batch.main()
    assert not output.exists()


@pytest.mark.parametrize('xml,valid', [('<routes><route id="1"/></routes>', True),
                                      ('<routes/>', False),
                                      ('<routes><route/><route/></routes>', False),
                                      ('<scenario><route/></scenario>', False)])
def test_automatic_export_requires_one_route(tmp_path, xml, valid):
    path = tmp_path / 'routes.xml'
    path.write_text(xml)
    if valid:
        validate_routes(path)
    else:
        with pytest.raises(ValueError, match='exactly one'):
            validate_routes(path)
