import hashlib
import json

import pytest

from feedback_pipeline.checkpoint_preflight import CheckpointPreflightError, record_preflight


def backend(tmp_path, report):
    path = tmp_path / 'backend.py'
    path.write_text('def inspect_checkpoint_capability(world):\n    return ' + repr(report) + '\n')
    return path


@pytest.mark.parametrize('status', ['unsupported', 'unknown', 'inconsistent'])
def test_report_is_stored_with_identity_and_never_allows_capture(tmp_path, status):
    module = backend(tmp_path, {'schema': 'carla-reactive-checkpoint-preflight-v1',
                                'status': status, 'start_frame': 9,
                                'end_frame': 10 if status == 'inconsistent' else 9,
                                'same_frame': status != 'inconsistent',
                                'actors': [], 'actor_counts': {},
                                'unsupported_reasons': [], 'unknown_conditions': []})
    ref = record_preflight(object(), backend_path=module, output_dir=tmp_path / 'out',
                           route_index=2, repetition=0, scenario='test')
    path = tmp_path / 'out' / 'route-2-rep-0.json'
    saved = json.loads(path.read_text())
    assert saved['report']['status'] == status
    assert saved['stage'] == 'after_sensor_setup'
    assert saved['checkpoint_capture_allowed'] is False
    assert saved['backend']['sha256'] == hashlib.sha256(module.read_bytes()).hexdigest()
    assert ref['sha256'] == hashlib.sha256(path.read_bytes()).hexdigest()
    assert ref['checkpoint_capture_allowed'] is False
    with pytest.raises(FileExistsError):
        record_preflight(object(), backend_path=module, output_dir=tmp_path / 'out',
                         route_index=2, repetition=0, scenario='test')


@pytest.mark.parametrize('report', [
    {'schema': 'wrong', 'status': 'unknown', 'start_frame': 1, 'end_frame': 1},
    {'schema': 'carla-reactive-checkpoint-preflight-v1', 'status': 'supported', 'start_frame': 1, 'end_frame': 1},
    {'schema': 'carla-reactive-checkpoint-preflight-v1', 'status': 'unknown', 'start_frame': None, 'end_frame': 1},
])
def test_invalid_backend_report_fails_closed_and_is_recorded(tmp_path, report):
    module = backend(tmp_path, report)
    with pytest.raises(CheckpointPreflightError):
        record_preflight(object(), backend_path=module, output_dir=tmp_path / 'out',
                         route_index=0, repetition=0, scenario='test')
    saved = json.loads((tmp_path / 'out' / 'route-0-rep-0.json').read_text())
    assert saved['checkpoint_capture_allowed'] is False
    assert saved['report'] is None and saved['error']


def test_missing_backend_is_recorded_and_fails_closed(tmp_path):
    with pytest.raises(CheckpointPreflightError):
        record_preflight(object(), backend_path=tmp_path / 'missing.py', output_dir=tmp_path / 'out',
                         route_index=0, repetition=0, scenario='test')
    saved = json.loads((tmp_path / 'out' / 'route-0-rep-0.json').read_text())
    assert saved['backend'] is None and 'FileNotFoundError' in saved['error']


def test_missing_backend_configuration_is_recorded(tmp_path):
    with pytest.raises(CheckpointPreflightError):
        record_preflight(object(), backend_path=None, output_dir=tmp_path / 'out',
                         route_index=0, repetition=0, scenario='test')
    saved = json.loads((tmp_path / 'out' / 'route-0-rep-0.json').read_text())
    assert saved['checkpoint_capture_allowed'] is False and saved['error']

