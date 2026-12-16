from feedback_pipeline.navigation_lifecycle_audit import audit_navigation_lifecycle


def test_summarizes_frame_gaps_without_claiming_rng_state():
    events = [{'kind': 'navigation_sensor_registered', 'tag': 'GPS', 'sensor_type': 'sensor.other.gnss',
               'sensor_id': 3, 'attributes': {'noise_seed': '0'}, 'registration_context': {'frame': 9}},
              {'kind': 'navigation_sensor_callback', 'tag': 'GPS', 'sensor_id': 3, 'frame': 10, 'callback_index': 1},
              {'kind': 'navigation_sensor_callback', 'tag': 'GPS', 'sensor_id': 3, 'frame': 12, 'callback_index': 2},
              {'kind': 'navigation_sensor_callback', 'tag': 'GPS', 'sensor_id': 3, 'frame': 13, 'callback_index': 3}]
    report = audit_navigation_lifecycle(events, 12)
    assert report['sensors']['GPS']['status'] == 'observed'
    assert report['sensors']['GPS']['callback_count'] == 2
    assert report['sensors']['GPS']['frame_gaps'] == [{'from': 10, 'to': 12}]
    assert report['sensors']['IMU']['status'] == 'unavailable'
    assert report['training_ready'] is False


def test_rejects_missing_callback_index_and_ambiguous_registrations():
    reg = {'kind': 'navigation_sensor_registered', 'tag': 'GPS', 'sensor_type': 'sensor.other.gnss',
           'sensor_id': 3, 'registration_context': {'frame': 9}}
    callback = {'kind': 'navigation_sensor_callback', 'tag': 'GPS', 'sensor_id': 3,
                'frame': 10, 'callback_index': 2}
    assert audit_navigation_lifecycle([reg, callback], 10)['sensors']['GPS']['status'] == 'incomplete'
    assert audit_navigation_lifecycle([reg, dict(reg)], 10)['sensors']['GPS']['status'] == 'unavailable'
