import json
from types import SimpleNamespace
import pytest
from feedback_pipeline.benchmark_control_replay import BenchmarkControlReplay


def trace(path):
    controls = {'steer': .1, 'throttle': .5, 'brake': 0., 'gear': 0,
                'reverse': False, 'hand_brake': False, 'manual_gear_shift': False}
    settings = {'kind': 'run_settings', 'scenario': 'route', 'route_index': 0, 'repetition': 0,
                'map': 'Town02', 'fixed_delta_seconds': .05, 'process_seed': '0', 'python_hash_seed': '0',
                'traffic_manager_seed': '0', 'sensor_noise_seed': '0', 'scenario_seed': 2000,
                'synchronous_mode': True, 'substepping': True, 'max_substep_delta_time': .01,
                'max_substeps': 10, 'deterministic_ragdolls': True}
    rows = [settings]
    for i in (10, 11, 12):
        rows += [{'kind': 'observation', 'frame': i, 'policy_command': controls},
                 {'kind': 'submitted_control', 'frame': i, 'policy_command': controls,
                  'submitted_command': controls}, {'kind': 'frame', 'frame': i, 'offset': i-10}]
    rows.append({'kind': 'trace_complete', 'dropped': 0})
    for i, row in enumerate(rows): row['sequence'] = i
    path.write_text(''.join(json.dumps(row) + '\n' for row in rows))
    return settings


def test_replays_controls_by_relative_frame_and_stops_at_boundary(tmp_path):
    path = tmp_path / 'trace.jsonl'
    settings = trace(path)
    replay = BenchmarkControlReplay(path, until_frame=11)
    values = {k: v for k, v in settings.items() if k not in ('kind', 'sequence')}
    values['map_name'] = values.pop('map')
    replay.validate_route(**values)
    assert replay.next(100, lambda **kwargs: SimpleNamespace(**kwargs))[0] == 10
    frame, command = replay.next(101, lambda **kwargs: SimpleNamespace(**kwargs))
    assert frame == 11 and command.throttle == .5 and replay.done
    with pytest.raises(RuntimeError, match='exhausted'):
        replay.next(102, lambda **kwargs: kwargs)


def test_rejects_route_mismatch_frame_skip_and_missing_boundary(tmp_path):
    path = tmp_path / 'trace.jsonl'
    settings = trace(path)
    replay = BenchmarkControlReplay(path)
    values = {k: v for k, v in settings.items() if k not in ('kind', 'sequence')}
    values['map_name'] = values.pop('map')
    values['scenario_seed'] = 999
    with pytest.raises(ValueError, match='scenario_seed'):
        replay.validate_route(**values)
    replay.next(100, lambda **kwargs: kwargs)
    with pytest.raises(RuntimeError, match='frame sequence'):
        replay.next(102, lambda **kwargs: kwargs)
    with pytest.raises(ValueError, match='last source frame'):
        BenchmarkControlReplay(path, until_frame=99)


def test_audit_checks_source_mapping_and_control_stream(tmp_path, monkeypatch):
    from feedback_pipeline import benchmark_control_replay_audit as audit
    from feedback_pipeline.benchmark_trace_compare import read_trace
    path = tmp_path / 'trace.jsonl'
    trace(path)
    records, frames, settings = read_trace(path)
    from feedback_pipeline.benchmark_trace import WEATHER_FIELDS
    for frame in frames:
        frame['weather'] = {key: 0. for key in WEATHER_FIELDS}
    monkeypatch.setattr(audit, 'compare_traces', lambda *args: {
        'first_differences': {'ego_state': {'offset': 1, 'detail': {}}}})
    target = list(records[:-1])
    for i, frame in enumerate((10, 11, 12)):
        target.append({'kind': 'replayed_control', 'frame': frame, 'source_frame': frame,
                       'source_trace_sha256': 'x'})
    target.append({'kind': 'replay_control_complete', 'frame': 12, 'source_frame': 12, 'count': 3})
    target_settings = dict(settings, control_replay_source_sha256='x',
                           control_replay_source_first_frame=10, control_replay_source_last_frame=12)
    result = audit.audit_control_replay(records, frames, settings, target, frames, target_settings, 'x')
    assert result['control_stream_complete'] and result['control_errors'] == []
    assert result['earliest_observed_difference_offset'] == 1
    target[-2]['source_frame'] = 99
    assert audit.audit_control_replay(records, frames, settings, target, frames, target_settings, 'x')['control_errors']


def test_replay_rejects_unseeded_or_asynchronous_settings(tmp_path):
    path = tmp_path / 'trace.jsonl'
    settings = trace(path)
    replay = BenchmarkControlReplay(path)
    values = {k: v for k, v in settings.items() if k not in ('kind', 'sequence')}
    values['map_name'] = values.pop('map')
    values['process_seed'] = None
    with pytest.raises(ValueError, match='process_seed'):
        replay.validate_route(**values)
    values['process_seed'] = '0'
    values['synchronous_mode'] = False
    with pytest.raises(ValueError, match='synchronous'):
        replay.validate_route(**values)
