from feedback_pipeline.benchmark_submitted_control_audit import audit_submitted_controls


def test_audit_detects_missing_duplicate_and_policy_mismatch():
    def control(i):
        return {'steer': i, 'throttle': 0., 'brake': 0., 'gear': 1,
                'reverse': False, 'hand_brake': False, 'manual_gear_shift': False}
    observations = [{'kind': 'observation', 'frame': i, 'policy_command': control(i)} for i in (4, 5)]
    commands = [{'kind': 'submitted_control', 'frame': i, 'policy_command': control(i),
                 'submitted_command': control(i)} for i in (4, 5)]
    frames = [{'frame': i} for i in (4, 5)]
    assert audit_submitted_controls(observations + commands, frames)['valid']
    missing = audit_submitted_controls(observations + commands[:1], frames)
    assert not missing['valid'] and missing['missing_submitted_frames'] == [5]
    duplicate = audit_submitted_controls(observations + commands + commands[:1], frames)
    assert not duplicate['valid'] and duplicate['duplicate_frames'] == [4]
    commands[1]['policy_command'] = control(99)
    mismatch = audit_submitted_controls(observations + commands, frames)
    assert not mismatch['valid'] and mismatch['policy_mismatch_frames'] == [5]


def test_audit_rejects_missing_or_invalid_controls_and_frame_gaps():
    def command(frame, steer=0.):
        value = {'steer': steer, 'throttle': 0., 'brake': 0., 'gear': 0,
                 'reverse': False, 'hand_brake': False, 'manual_gear_shift': False}
        return [{'kind': 'observation', 'frame': frame, 'policy_command': value},
                {'kind': 'submitted_control', 'frame': frame, 'policy_command': value,
                 'submitted_command': value}]
    rows = command(4) + command(6, float('nan'))
    report = audit_submitted_controls(rows, [{'frame': 4}, {'frame': 6}])
    assert not report['valid']
    assert report['invalid_control_frames'] == [6]
    assert report['submitted_frame_gaps'] == [(4, 6)]
    assert not audit_submitted_controls([], [{'frame': 4}])['valid']


def test_audit_reports_following_observed_gear_difference():
    def ctrl(gear):
        return {'steer': 0., 'throttle': .5, 'brake': 0., 'gear': gear,
                'reverse': False, 'hand_brake': False, 'manual_gear_shift': False}
    records = []
    frames = []
    for i in (4, 5):
        records += [{'kind': 'observation', 'frame': i, 'policy_command': ctrl(0)},
                    {'kind': 'submitted_control', 'frame': i, 'policy_command': ctrl(0),
                     'submitted_command': ctrl(0)}]
        frames.append({'frame': i, 'ego_id': 1, 'actors': [{'id': 1, 'observed_control': ctrl(1)}]})
    report = audit_submitted_controls(records, frames)
    assert report['valid']
    assert report['following_observed_control']['compared'] == 1
    assert report['following_observed_control']['different_fields'] == {'gear': 1}
