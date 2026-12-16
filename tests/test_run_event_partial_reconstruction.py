from pathlib import Path
from types import SimpleNamespace
import pytest
from scripts.run_event_partial_reconstruction import (build_probe_command, verify_recorded_replay,
    navigation_history_matches, common_history_matches, verify_benchmark_pdm_trace)
from feedback_pipeline.pdm_comparison_assessment import DEFAULT_TOLERANCES


def test_probe_command_preserves_worker_path_and_enables_source_sensor_alignment(tmp_path):
    python = tmp_path / 'venv' / 'bin' / 'python'
    python.parent.mkdir(parents=True)
    python.symlink_to('/bin/true')
    args = SimpleNamespace(replay_trace=Path('/tmp/replay'), port=30000, tm_port=50000,
        bundle=Path('/tmp/bundle'), feedback_data=Path('/tmp/store'), route=Path('/tmp/route'),
        policy='pdm', pdm_python=python)
    command = build_probe_command(args, tmp_path / 'output', {'batch_call_id': 3, 'follow_frames': 159})
    assert '--match-source-navigation-age' in command
    assert command[command.index('--pdm-python') + 1] == str(python)
    assert command[command.index('--batch-call-id') + 1] == '3'
    assert '--scenario-recorded-controls' not in command


def test_replay_preflight_rejects_missing_or_divergent_actor_observations():
    audit = {'control_stream_complete': True, 'control_errors': [],
             'comparison': {'comparable_settings': True, 'shared_frames': 2, 'frames_a': 2, 'frames_b': 2},
             'same_id_actor_observations': {'pairs': 2, 'frames_with_different_id_sets': 0,
                 'id_type_role_mismatches': 0, 'read_failures': 0, 'maximum_errors': {
                     'position_m': 0., 'rotation_deg': 0., 'velocity_mps': 0.,
                     'angular_velocity_degps': 0., 'acceleration_mps2': 0.}}}
    verify_recorded_replay(audit, {'compared_fields_match': True})
    audit['same_id_actor_observations']['maximum_errors']['position_m'] = .06
    with pytest.raises(ValueError, match='actor motion'):
        verify_recorded_replay(audit, {'compared_fields_match': True})
    audit['same_id_actor_observations']['maximum_errors']['position_m'] = 0.
    audit['same_id_actor_observations']['read_failures'] = 1
    with pytest.raises(ValueError, match='coverage'):
        verify_recorded_replay(audit, {'compared_fields_match': True})


def test_navigation_history_requires_complete_matching_gps_and_imu():
    value = {'training_ready': False, 'samples_through_candidate': 22,
             'exact_matches_through_candidate': {'GPS': 22, 'IMU': 22}}
    assert navigation_history_matches(value)
    value['exact_matches_through_candidate']['GPS'] = 21
    assert not navigation_history_matches(value)
    assert not navigation_history_matches({})


def test_common_history_requires_complete_matching_actor_motion():
    value = {'training_ready': False, 'samples': [{} for _ in range(11)], 'unmatched_frames': 0,
             'actor_type_mismatches': 0, 'matched_actor_observations': 11,
             'max_ego_errors': {key: 0. for key in DEFAULT_TOLERANCES},
             'max_actor_errors': {key: 0. for key in DEFAULT_TOLERANCES}}
    assert common_history_matches(value)
    value['max_actor_errors']['position_m'] = .06
    assert not common_history_matches(value)


def test_full_benchmark_trace_requires_matching_source_candidate_and_route():
    records = [{'kind': 'diagnostic_pdm_start', 'source_frame': 100, 'training_ready': False},
               {'kind': 'dense_route', 'route': {'points': [1, 2]}}]
    settings = {'control_replay_source_sha256': 'abc'}
    verify_benchmark_pdm_trace(records, settings, 'abc', 100, [{'points': [1, 2]}])
    with pytest.raises(ValueError, match='does not match'):
        verify_benchmark_pdm_trace(records, settings, 'abc', 101, [{'points': [1, 2]}])
    with pytest.raises(ValueError, match='does not match'):
        verify_benchmark_pdm_trace(records, settings, 'other', 100, [{'points': [1, 2]}])
