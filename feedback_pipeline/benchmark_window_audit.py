"""Read-only audit of recorded benchmark windows for later continuation work."""

import hashlib
import json

from .control_alignment import compare_observed_controls
from .preflight_window_anchor import select_preflight_window_anchor
from types import SimpleNamespace

CAMERAS = ('CAM_FRONT', 'CAM_FRONT_LEFT', 'CAM_FRONT_RIGHT',
           'CAM_BACK', 'CAM_BACK_LEFT', 'CAM_BACK_RIGHT')
SENSORS = ('GPS', 'IMU', 'SPEED')
CONTROL_KEYS = ('steer', 'throttle', 'brake', 'reverse', 'hand_brake', 'gear', 'manual_gear_shift')


def summarize_candidate_capability(preflight, raw):
    """Summarize the attached diagnostic report, without certifying a checkpoint."""
    if not isinstance(preflight, dict) or preflight.get('status') != 'sampled':
        raise ValueError('no sampled candidate report')
    if not isinstance(raw, bytes) or hashlib.sha256(raw).hexdigest() != preflight.get('sha256'):
        raise ValueError('candidate report digest mismatch')
    try:
        envelope = json.loads(raw)
    except (ValueError, UnicodeDecodeError) as exc:
        raise ValueError('invalid candidate report JSON') from exc
    if (not isinstance(envelope, dict) or
            envelope.get('schema') != 'feedback-rolling-checkpoint-preflight-v1' or
            envelope.get('candidate_frame') != preflight.get('frame') or
            envelope.get('candidate_time_seconds') != preflight.get('simulation_time_seconds') or
            envelope.get('checkpoint_capture_allowed') is not False):
        raise ValueError('candidate report does not match trigger metadata')
    report = envelope.get('report')
    if (not isinstance(report, dict) or report.get('status') != preflight.get('capability_status') or
            report.get('start_frame') != preflight.get('frame')):
        raise ValueError('candidate capability report does not match trigger metadata')
    fields = ('actor_counts', 'unsupported_reasons', 'unknown_conditions', 'read_errors', 'limitations')
    tree = envelope.get('scenario_tree_inventory')
    tree_summary = None
    if tree is not None:
        if (not isinstance(tree, dict) or tree.get('schema') != 'feedback-scenario-tree-inventory-v1' or
                not isinstance(tree.get('nodes'), list)):
            raise ValueError('invalid scenario tree inventory')
        statuses, types = {}, {}
        for node in tree['nodes']:
            if not isinstance(node, dict) or not isinstance(node.get('status'), str) or not isinstance(node.get('type'), str):
                raise ValueError('invalid scenario tree inventory node')
            statuses[node['status']] = statuses.get(node['status'], 0) + 1
            types[node['type']] = types.get(node['type'], 0) + 1
        tree_summary = {name: tree.get(name) for name in
                        ('start_frame', 'end_frame', 'same_frame', 'matches_candidate_frame',
                         'truncated', 'errors', 'limitations')}
        tree_summary.update({'node_count': len(tree['nodes']), 'status_counts': statuses, 'type_counts': types})
    return {'capability_status': report['status'],
            **{name: report.get(name) for name in fields},
            'scenario_tree_inventory': tree_summary,
            'scenario_tree_inventory_error': envelope.get('scenario_tree_inventory_error'),
            'scope': 'diagnostic report only; not a simulator checkpoint or replay verification'}


def audit_benchmark_window(store, anchor_id, *, verify_artifacts=False):
    """Inspect stored evidence; do not change records or certify replayability."""
    def get(record_id):
        return store.get(record_id, verify_artifacts=verify_artifacts)

    anchor = get(anchor_id)
    if anchor.kind != 'anchor':
        raise ValueError('expected an anchor')
    trigger = get(anchor.trigger_id)
    windows = [get(window_id) for window_id in store.list_ids('event_window')]
    windows = [window for window in windows if window.trigger_id == trigger.id]
    if len(windows) != 1:
        raise ValueError('expected exactly one window for the anchor trigger')
    window = windows[0]
    frames = [get(frame_id) for frame_id in window.frame_ids]
    frame_ids = [frame.id for frame in frames]
    if anchor.frame_id not in frame_ids or trigger.frame_id not in frame_ids:
        raise ValueError('anchor and trigger must both be present in the window')
    if any(frame.kind != 'frame' or frame.run_id != trigger.run_id for frame in frames):
        raise ValueError('window contains frames from a different run')
    anchor_index, trigger_index = frame_ids.index(anchor.frame_id), frame_ids.index(trigger.frame_id)
    if trigger_index < anchor_index:
        raise ValueError('trigger precedes the anchor')
    consecutive = all(b.frame_number == a.frame_number + 1 and
                      b.simulation_time_seconds > a.simulation_time_seconds
                      for a, b in zip(frames, frames[1:]))
    camera_missing = {name: 0 for name in CAMERAS}
    camera_unsynced = {name: 0 for name in CAMERAS}
    sensor_missing = {name: 0 for name in SENSORS}
    sensor_unsynced = {name: 0 for name in SENSORS}
    commands_missing = observed_missing = submitted_missing = 0
    wrapper_changes = 0
    for frame in frames:
        sensor_frames = frame.metadata.get('sensor_frames', {})
        for name in CAMERAS:
            if name not in frame.artifacts:
                camera_missing[name] += 1
            elif sensor_frames.get(name) != frame.frame_number:
                camera_unsynced[name] += 1
        values = frame.policy_context.get('sensor_values', {})
        for name in SENSORS:
            item = values.get(name)
            if not isinstance(item, dict) or 'value' not in item:
                sensor_missing[name] += 1
            elif item.get('frame') != frame.frame_number:
                sensor_unsynced[name] += 1
        for key in ('policy_command', 'ego_control_observed'):
            control = frame.policy_context.get(key)
            missing = not isinstance(control, dict) or any(field not in control for field in CONTROL_KEYS)
            if key == 'policy_command':
                commands_missing += int(missing)
            else:
                observed_missing += int(missing)
        submitted = frame.policy_context.get('benchmark_submitted_command')
        if not isinstance(submitted, dict) or any(field not in submitted for field in CONTROL_KEYS):
            submitted_missing += 1
        elif isinstance(frame.policy_context.get('policy_command'), dict):
            wrapper_changes += int(any(frame.policy_context['policy_command'].get(field) != submitted[field]
                                       for field in CONTROL_KEYS))
    comparison, comparison_error = None, None
    if consecutive and not commands_missing and not observed_missing and len(frames) >= 2:
        try:
            comparison = compare_observed_controls(frames)
        except ValueError as exc:
            comparison_error = str(exc)
    submitted_comparison, submitted_comparison_error = None, None
    if consecutive and not submitted_missing and not observed_missing and len(frames) >= 2:
        try:
            submitted_comparison = compare_observed_controls(frames, command_key='benchmark_submitted_command')
        except ValueError as exc:
            submitted_comparison_error = str(exc)
    anchor_time = frames[anchor_index].simulation_time_seconds
    history_seconds = anchor_time - frames[0].simulation_time_seconds
    future_seconds = frames[-1].simulation_time_seconds - anchor_time
    preflight = trigger.metadata.get('checkpoint_preflight')
    preflight_frame = preflight.get('frame') if isinstance(preflight, dict) else None
    preflight_window = None
    preflight_capability, preflight_capability_error = None, None
    if isinstance(preflight, dict):
        try:
            artifact = trigger.artifacts.get('checkpoint_preflight')
            raw = store.read_artifact(artifact) if artifact is not None else None
            captured = [SimpleNamespace(number=frame.frame_number, time=frame.simulation_time_seconds) for frame in frames]
            incomplete = (window.reason or 'event window not complete' if window.status != 'complete' else
                          'missing simulation frames' if not consecutive else None)
            preflight_window = select_preflight_window_anchor(preflight, raw, captured,
                frames[trigger_index].frame_number, frames[trigger_index].simulation_time_seconds, incomplete)
            if preflight.get('status') == 'sampled':
                try:
                    preflight_capability = summarize_candidate_capability(preflight, raw)
                except ValueError as exc:
                    preflight_capability_error = str(exc)
        except (ValueError, OSError) as exc:
            preflight_window = {'status': 'failed', 'reason': 'preflight report unavailable: ' + str(exc),
                                'checkpoint_capture_allowed': False}
            preflight_capability_error = str(exc)
    return {'scope': 'stored benchmark window audit; no simulator reconstruction or training validation',
        'anchor_id': anchor.id, 'trigger_id': trigger.id, 'window_id': window.id,
        'trigger_type': trigger.trigger_type, 'trigger_source': trigger.evidence.get('source'),
        'window_status': window.status, 'window_reason': window.reason,
        'window_dropped_frames_cumulative': window.metadata.get('dropped_frames'),
        'frames': len(frames), 'consecutive': consecutive,
        'anchor_index': anchor_index, 'trigger_index': trigger_index,
        'history_matches_anchor': frame_ids[:anchor_index] == anchor.observation_history,
        'history_seconds': history_seconds, 'future_seconds': future_seconds,
        'has_one_second_history': history_seconds >= 1.0 - 1e-6,
        'has_three_second_continuation': future_seconds >= 3.0 - 1e-6,
        'camera_missing_frames': camera_missing, 'camera_unsynchronized_frames': camera_unsynced,
        'sensor_missing_frames': sensor_missing, 'sensor_unsynchronized_frames': sensor_unsynced,
        'frames_missing_policy_command': commands_missing, 'frames_missing_observed_control': observed_missing,
        'frames_missing_benchmark_submitted_command': submitted_missing,
        'frames_with_wrapper_command_changes': wrapper_changes,
        'control_comparison': comparison, 'control_comparison_error': comparison_error,
        'submitted_control_comparison': submitted_comparison,
        'submitted_control_comparison_error': submitted_comparison_error,
        'simulator_checkpoint_present': 'simulator_checkpoint' in anchor.artifacts,
        'checkpoint_preflight': preflight,
        'preflight_capability': preflight_capability,
        'preflight_capability_error': preflight_capability_error,
        'preflight_candidate_window': preflight_window,
        'checkpoint_preflight_report_present': 'checkpoint_preflight' in trigger.artifacts,
        'preflight_candidate_in_window': (preflight_frame in [frame.frame_number for frame in frames]
                                          if type(preflight_frame) is int else None),
        'preflight_candidate_matches_anchor': (preflight_frame == frames[anchor_index].frame_number
                                               if type(preflight_frame) is int else None),
        'replay_verified': anchor.metadata.get('replay_verified') is True,
        'replay_verification_scope': anchor.metadata.get('replay_verification_scope'),
        'artifact_digests_verified': verify_artifacts,
        'limitations': ['metadata and stored evidence only', 'no ScenarioRunner reconstruction or policy safety judgment',
                        'a matching observed control does not prove which command was applied']}
