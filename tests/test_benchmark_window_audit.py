import hashlib
import json
import pytest
import sqlite3
from feedback_pipeline.benchmark_window_audit import CAMERAS, SENSORS, audit_benchmark_window, summarize_candidate_capability
from feedback_pipeline.contracts import Anchor, CollectionRun, EventWindow, Frame, TrainingRound, Trigger
from feedback_pipeline.store import FeedbackStore
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore


def test_candidate_capability_summary_checks_identity_and_preserves_unknowns():
    report = {'status': 'unsupported', 'start_frame': 12, 'actor_counts': {'vehicle': 10},
              'unsupported_reasons': ['sensors_outside_reactive_workflow'],
              'unknown_conditions': ['scenario_runner_python_state_and_pending_operations'],
              'read_errors': [], 'limitations': ['not a checkpoint']}
    envelope = {'schema': 'feedback-rolling-checkpoint-preflight-v1', 'candidate_frame': 12,
                'candidate_time_seconds': 0.6, 'checkpoint_capture_allowed': False, 'report': report}
    raw = json.dumps(envelope).encode()
    metadata = {'status': 'sampled', 'frame': 12, 'simulation_time_seconds': 0.6,
                'capability_status': 'unsupported', 'sha256': hashlib.sha256(raw).hexdigest()}
    result = summarize_candidate_capability(metadata, raw)
    assert result['actor_counts']['vehicle'] == 10
    assert result['unknown_conditions'] == ['scenario_runner_python_state_and_pending_operations']
    assert result['unsupported_reasons'] == ['sensors_outside_reactive_workflow']
    with pytest.raises(ValueError, match='digest'):
        summarize_candidate_capability(metadata, raw + b' ')
    with pytest.raises(ValueError, match='does not match'):
        summarize_candidate_capability({**metadata, 'frame': 13}, raw)
    with pytest.raises(ValueError, match='does not match'):
        summarize_candidate_capability({**metadata, 'capability_status': 'supported'}, raw)


def test_candidate_capability_includes_tree_inventory_summary():
    report = {'status': 'unsupported', 'start_frame': 12}
    tree = {'schema': 'feedback-scenario-tree-inventory-v1', 'start_frame': 12, 'end_frame': 12,
            'same_frame': True, 'matches_candidate_frame': True, 'truncated': False, 'errors': [],
            'nodes': [{'type': 'sample.Behavior', 'status': 'RUNNING'},
                      {'type': 'sample.Behavior', 'status': 'INVALID'}]}
    envelope = {'schema': 'feedback-rolling-checkpoint-preflight-v1', 'candidate_frame': 12,
                'candidate_time_seconds': .6, 'checkpoint_capture_allowed': False, 'report': report,
                'scenario_tree_inventory': tree}
    raw = json.dumps(envelope).encode()
    metadata = {'status': 'sampled', 'frame': 12, 'simulation_time_seconds': .6,
                'capability_status': 'unsupported', 'sha256': hashlib.sha256(raw).hexdigest()}
    summary = summarize_candidate_capability(metadata, raw)['scenario_tree_inventory']
    assert summary['node_count'] == 2
    assert summary['type_counts'] == {'sample.Behavior': 2}
    assert summary['status_counts'] == {'RUNNING': 1, 'INVALID': 1}
    assert summary['matches_candidate_frame'] is True


def test_window_audit_surfaces_attached_candidate_capability(tmp_path):
    with FeedbackStore(tmp_path) as store:
        make_window(store)
        report = {'status': 'unsupported', 'start_frame': 10,
                  'actor_counts': {'vehicle': 2}, 'unknown_conditions': ['scenario_state'],
                  'unsupported_reasons': ['sensors'], 'read_errors': [], 'limitations': []}
        envelope = {'schema': 'feedback-rolling-checkpoint-preflight-v1', 'candidate_frame': 10,
                    'candidate_time_seconds': 0.0, 'checkpoint_capture_allowed': False, 'report': report}
        raw = json.dumps(envelope).encode()
        trigger = store.get('trigger')
        trigger.metadata['checkpoint_preflight'] = {'status': 'sampled', 'frame': 10,
            'simulation_time_seconds': 0.0, 'trigger_time_seconds': .1, 'actual_before_seconds': .1,
            'checkpoint_capture_allowed': False, 'capability_status': 'unsupported',
            'sha256': hashlib.sha256(raw).hexdigest()}
        trigger.artifacts['checkpoint_preflight'] = store.put_artifact(raw, 'application/json')
        store.save(trigger)
        result = audit_benchmark_window(store, 'anchor')
        assert result['preflight_capability_error'] is None
        assert result['preflight_capability']['unknown_conditions'] == ['scenario_state']
        assert result['preflight_capability']['unsupported_reasons'] == ['sensors']
        assert result['preflight_capability']['actor_counts'] == {'vehicle': 2}


def make_window(store, *, gap=False, missing_control=False, unsynchronized=False, preflight=False):
    artifact = store.put_artifact(b'image', 'image/png')
    control = {'steer': 0.1, 'throttle': 0.5, 'brake': 0.0, 'reverse': False,
               'hand_brake': False, 'gear': 1, 'manual_gear_shift': False}
    frames = []
    for i in range(3):
        number = 10 + i + (1 if gap and i == 2 else 0)
        sensors = {name: {'frame': number, 'value': [0]} for name in SENSORS}
        if unsynchronized and i == 1:
            sensors['GPS']['frame'] += 1
        context = {'sensor_values': sensors, 'policy_command': dict(control),
                   'ego_control_observed': dict(control)}
        if missing_control and i == 1:
            del context['policy_command']
        frames.append(Frame('f{}'.format(i), run_id='run', frame_number=number,
            simulation_time_seconds=i * .05, policy_context=context,
            metadata={'sensor_frames': {name: number for name in CAMERAS}},
            artifacts={name: artifact for name in CAMERAS}))
    trigger = Trigger('trigger', run_id='run', frame_id='f2', trigger_type='collision',
                      evidence={'source': 'COLLISION_VEHICLE'},
                      metadata={'checkpoint_preflight': {'status': 'sampled', 'frame': 10}}
                      if preflight else {},
                      artifacts={'checkpoint_preflight': store.put_artifact(b'{}', 'application/json')}
                      if preflight else {})
    anchor = Anchor('anchor', trigger_id='trigger', frame_id='f1', observation_history=['f0'],
                    metadata={'replay_verified': False})
    window = EventWindow('window', trigger_id='trigger', frame_ids=[f.id for f in frames], status='complete')
    store.save(TrainingRound('round'), CollectionRun('run', round_id='round'), *frames, trigger, anchor, window)


def test_audit_exposes_short_history_and_absent_checkpoint_without_claiming_replay(tmp_path):
    with FeedbackStore(tmp_path) as store:
        make_window(store)
        result = audit_benchmark_window(store, 'anchor', verify_artifacts=True)
        assert result['window_status'] == 'complete' and result['consecutive']
        assert result['history_matches_anchor'] and not result['has_one_second_history']
        assert not result['has_three_second_continuation']
        assert not result['simulator_checkpoint_present'] and not result['replay_verified']
        assert result['control_comparison']['compared_pairs'] == 2
        assert result['control_comparison']['mismatched_pairs'] == 0
        assert result['frames_missing_benchmark_submitted_command'] == 3
        assert result['submitted_control_comparison'] is None
        assert result['artifact_digests_verified']


def test_audit_reports_wrapper_changes(tmp_path):
    with FeedbackStore(tmp_path) as store:
        make_window(store)
        frame = store.get('f0')
        frame.policy_context['benchmark_submitted_command'] = dict(frame.policy_context['policy_command'])
        frame.policy_context['benchmark_submitted_command']['manual_gear_shift'] = True
        store.save(frame)
        result = audit_benchmark_window(store, 'anchor')
        assert result['frames_missing_benchmark_submitted_command'] == 2
        assert result['frames_with_wrapper_command_changes'] == 1


def test_audit_compares_submitted_commands_with_following_observations(tmp_path):
    with FeedbackStore(tmp_path) as store:
        make_window(store)
        for i in range(3):
            frame = store.get('f{}'.format(i))
            frame.policy_context['benchmark_submitted_command'] = dict(frame.policy_context['policy_command'])
            if i == 0:
                frame.policy_context['benchmark_submitted_command']['steer'] = 0.9
            store.save(frame)
        result = audit_benchmark_window(store, 'anchor')
        assert result['frames_missing_benchmark_submitted_command'] == 0
        assert result['control_comparison']['mismatched_pairs'] == 0
        assert result['submitted_control_comparison']['mismatched_pairs'] == 1


def test_audit_reports_gaps_unsynchronized_sensors_and_missing_controls(tmp_path):
    with FeedbackStore(tmp_path) as store:
        make_window(store, gap=True, missing_control=True, unsynchronized=True)
        result = audit_benchmark_window(store, 'anchor')
        assert not result['consecutive']
        assert result['sensor_unsynchronized_frames']['GPS'] == 1
        assert result['frames_missing_policy_command'] == 1
        assert result['control_comparison'] is None


def test_read_only_store_does_not_create_or_modify_records(tmp_path):
    root = tmp_path / 'existing'
    with FeedbackStore(root) as store:
        make_window(store)
    with ReadOnlyFeedbackStore(root) as store:
        assert audit_benchmark_window(store, 'anchor')['frames'] == 3
        with pytest.raises(ValueError, match='Read-only'):
            store.save(TrainingRound('another'))
        with pytest.raises(ValueError, match='Read-only'):
            store.put_artifact(b'not allowed')
        assert store.list_ids('training_round') == ['round']
    missing = tmp_path / 'missing'
    with pytest.raises(sqlite3.OperationalError):
        ReadOnlyFeedbackStore(missing)
    assert not missing.exists()


def test_invalid_controls_are_reported_as_comparison_errors(tmp_path):
    with FeedbackStore(tmp_path) as store:
        make_window(store)
        frame = store.get('f0')
        frame.policy_context['policy_command']['steer'] = 'invalid'
        store.save(frame)
        result = audit_benchmark_window(store, 'anchor')
        assert result['control_comparison'] is None
        assert 'finite numbers' in result['control_comparison_error']


def test_audit_distinguishes_preflight_candidate_from_anchor(tmp_path):
    with FeedbackStore(tmp_path) as store:
        make_window(store, preflight=True)
        result = audit_benchmark_window(store, 'anchor', verify_artifacts=True)
        assert result['checkpoint_preflight']['frame'] == 10
        assert result['checkpoint_preflight_report_present']
        assert result['preflight_candidate_in_window']
        assert result['preflight_candidate_matches_anchor'] is False
        assert not result['simulator_checkpoint_present']
