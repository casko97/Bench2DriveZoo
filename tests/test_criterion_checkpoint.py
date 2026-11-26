import hashlib
import json
import pytest
from feedback_pipeline.criterion_checkpoint import load_criterion_checkpoint


def make_capture(root):
    checkpoint = json.dumps({'prefix': [{'steer': 0.1}]}).encode()
    reference = json.dumps({'state': {'vehicle': 1}, 'navigation': {'SPEED': [0.]}}).encode()
    (root / 'selected_checkpoint.json').write_bytes(checkpoint)
    (root / 'selected_reference.json').write_bytes(reference)
    report = {'failure': None, 'actual_criterion_events': 1, 'accepted_triggers': 1,
              'events': [{'type': 'outside_route_lanes_infraction',
                          'checkpoint': {'status': 'captured', 'sha256': hashlib.sha256(checkpoint).hexdigest()}}],
              'selected_reference_sha256': hashlib.sha256(reference).hexdigest()}
    (root / 'report.json').write_text(json.dumps(report))
    return report


def test_loads_criterion_checkpoint_and_rejects_modified_reference(tmp_path):
    make_capture(tmp_path)
    _, event, recipe, reference = load_criterion_checkpoint(tmp_path)
    assert event['checkpoint']['status'] == 'captured'
    assert recipe['prefix'][0]['steer'] == .1
    assert reference['navigation']['SPEED'] == [0.]
    (tmp_path / 'selected_reference.json').write_text('{}')
    with pytest.raises(ValueError, match='observation digest'):
        load_criterion_checkpoint(tmp_path)


def test_rejects_missing_real_event_and_modified_checkpoint(tmp_path):
    report = make_capture(tmp_path)
    report['actual_criterion_events'] = 0
    (tmp_path / 'report.json').write_text(json.dumps(report))
    with pytest.raises(ValueError, match='real criterion'):
        load_criterion_checkpoint(tmp_path)
    make_capture(tmp_path)
    (tmp_path / 'selected_checkpoint.json').write_text('{}')
    with pytest.raises(ValueError, match='checkpoint digest'):
        load_criterion_checkpoint(tmp_path)
