from scripts import run_unaccepted_event_pdm as runner


def test_takeover_requires_start_and_every_control_frame(tmp_path, monkeypatch):
    trace = tmp_path / 'trace.jsonl'
    assert not runner.takeover_result(trace, 100)['completed']
    trace.touch()
    records = [{'kind': 'diagnostic_pdm_start', 'source_frame': 100}]
    records += [{'kind': 'diagnostic_pdm_control', 'source_frame': frame} for frame in range(100, 161)]
    monkeypatch.setattr(runner, 'read_trace', lambda _: (records, None, None))
    assert runner.takeover_result(trace, 100)['completed']
    records.pop(10)
    assert not runner.takeover_result(trace, 100)['completed']
    records.insert(10, {'kind': 'diagnostic_pdm_control', 'source_frame': 109})
    records.append({'kind': 'diagnostic_pdm_start', 'source_frame': 100})
    assert not runner.takeover_result(trace, 100)['completed']


def test_physical_capture_requires_full_ordered_window(tmp_path, monkeypatch):
    trace = tmp_path / 'trace.jsonl'
    trace.touch()
    records = [{'kind': 'diagnostic_physical_observation', 'source_frame': f} for f in range(80, 161)]
    monkeypatch.setattr(runner, 'read_trace', lambda _: (records, None, None))
    assert runner.physical_capture_complete(trace, 100)
    records.pop(10)
    assert not runner.physical_capture_complete(trace, 100)
