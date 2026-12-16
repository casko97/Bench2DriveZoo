import json
import pytest
from feedback_pipeline.benchmark_trace_compare import (compare_manifests, compare_traces, read_trace,
    read_provisional_trace_snapshot, summarize_worker)


def data(base, *, extra_actor=False, ego_x=0, digest='same'):
    settings = {'kind': 'run_settings', 'scenario': 'test', 'map': 'Town02', 'process_seed': '0'}
    frames, observations = [], []
    for offset in range(2):
        control = {'steer': 0, 'throttle': .5, 'brake': 0, 'reverse': False,
                   'hand_brake': False, 'manual_gear_shift': False, 'gear': 1}
        ego = {'id': base+1, 'type': 'vehicle.ego', 'role': 'hero',
               'transform': {'location': [ego_x if offset else 0, 0, 0], 'rotation': [0, 0, 0]},
               'velocity': [0, 0, 0], 'observed_control': control}
        actors = [ego]
        if extra_actor and offset:
            actors.append({'id': base+2, 'type': 'vehicle.other', 'role': 'background',
                           'transform': {'location': [5, 0, 0], 'rotation': [0, 0, 0]}, 'velocity': [0, 0, 0]})
        frames.append({'kind': 'frame', 'frame': base+offset, 'end_frame': base+offset,
                       'offset': offset, 'elapsed_seconds': 1+offset*.05,
                       'relative_seconds': offset*.05, 'ego_id': base+1,
                       'actors': actors, 'traffic_lights': [], 'failures': []})
        observations.append({'kind': 'observation', 'frame': base+offset,
            'sensors': {'CAM_FRONT': {'frame': base+offset, 'sha256': digest}},
            'policy_command': dict(control)})
    return [settings] + frames + observations, frames, settings


def test_compares_relative_frames_without_using_episode_actor_ids():
    a, b = data(100), data(500)
    assert compare_traces(*a, *b)['first_differences'] == {}
    b = data(500, extra_actor=True, ego_x=1, digest='different')
    result = compare_traces(*a, *b)
    assert result['first_differences']['ego_state']['offset'] == 1
    assert result['first_differences']['actor_counts']['offset'] == 1
    assert result['first_differences']['sensor:CAM_FRONT']['offset'] == 0
    assert result['ego_error_summary']['max_position']['position_error_m'] == 1


def test_hybrid_mode_difference_is_not_comparable():
    a = data(100)
    b = data(200)
    b[2]['diagnostic_tm_hybrid_disabled'] = True
    result = compare_traces(*a, *b)
    assert not result['comparable_settings']
    assert result['settings_difference']['diagnostic_tm_hybrid_disabled'] == [False, True]


def test_loader_rejects_unfinished_or_missing_frames(tmp_path):
    records, _, _ = data(100)
    path = tmp_path / 'trace.jsonl'
    for i, record in enumerate(records):
        record['sequence'] = i
    path.write_text(''.join(json.dumps(row)+'\n' for row in records))
    with pytest.raises(ValueError, match='close cleanly'):
        read_trace(path)
    records.append({'sequence': len(records), 'kind': 'trace_complete', 'dropped': 0})
    records[2]['offset'] = 0
    path.write_text(''.join(json.dumps(row)+'\n' for row in records))
    with pytest.raises(ValueError, match='out of order'):
        read_trace(path)


def test_provisional_snapshot_is_explicit_and_checks_integrity(tmp_path):
    records, _, _ = data(100)
    for i, record in enumerate(records):
        record['sequence'] = i
    path = tmp_path / 'snapshot.jsonl'
    content = ''.join(json.dumps(row) + '\n' for row in records)
    path.write_text(content)
    assert len(read_provisional_trace_snapshot(path)[1]) == 2
    with pytest.raises(ValueError, match='close cleanly'):
        read_trace(path)
    path.write_text(content[:-1])
    with pytest.raises(ValueError, match='incomplete line'):
        read_provisional_trace_snapshot(path)
    path.write_text(content + json.dumps({'sequence': len(records), 'kind': 'trace_complete', 'dropped': 0}) + '\n')
    with pytest.raises(ValueError, match='must not contain trace completion'):
        read_provisional_trace_snapshot(path)
    records[1]['sequence'] = 999
    path.write_text(''.join(json.dumps(row) + '\n' for row in records))
    with pytest.raises(ValueError, match='sequence is incomplete'):
        read_provisional_trace_snapshot(path)


def test_reports_skipped_frames_instead_of_assuming_consecutive_ticks():
    a, b = data(100), data(500)
    b[1][1]['offset'] = 2
    result = compare_traces(*a, *b)
    assert result['first_differences']['missing_frame'] == {'offset': 1,
        'detail': {'a_missing': False, 'b_missing': True}}


def test_manifest_comparison_reports_changed_or_missing_files():
    a = {'route': {'sha256': 'a'}, 'plugin': {'sha256': 'b'}}
    assert compare_manifests(a, dict(a))['matched']
    comparison = compare_manifests(a, {'route': {'sha256': 'c'}})
    assert not comparison['matched'] and set(comparison['differences']) == {'route', 'plugin'}
    assert comparison['missing_digest'] == ['plugin']


def test_worker_summary_does_not_confuse_handoff_with_completion():
    records = [{'kind': 'run_settings', 'sequence': 0},
        {'kind': 'scenario_frame_handoff', 'sequence': 1, 'frame': 10, 'requested_frame': 10},
        {'kind': 'scenario_worker_begin', 'sequence': 2, 'frame': 10, 'method': 'build_scenarios'},
        {'kind': 'scenario_worker_end', 'sequence': 3, 'frame': 12, 'method': 'build_scenarios'}]
    summary = summarize_worker(records, records[0])
    assert summary['handoffs'] == 1 and summary['handoff_frame_mismatches'] == 0
    assert summary['worker_methods']['build_scenarios']['max_frame_span'] == 2
    assert summary['worker_methods']['build_scenarios']['spanned_later_frames'] == 1
