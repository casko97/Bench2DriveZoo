import pytest
from feedback_pipeline.navigation_start_plan import plan_navigation_start


def source():
    events = []
    for tag, typ, sensor, seed in (('GPS', 'sensor.other.gnss', 1, '0'), ('IMU', 'sensor.other.imu', 2, '1')):
        events.append({'kind': 'navigation_sensor_registered', 'tag': tag, 'sensor_type': typ,
                       'sensor_id': sensor, 'attributes': {'noise_seed': seed, 'sensor_tick': '0.0'},
                       'registration_context': {'frame': 9}})
        events.extend({'kind': 'navigation_sensor_callback', 'tag': tag, 'sensor_id': sensor,
                       'frame': frame, 'callback_index': frame-9} for frame in range(10, 21))
    return {'candidate_frame': 20, 'settings': {'sensor_lifecycle_trace': True}, 'trace_events': events}


def test_plan_maps_source_start_to_target_setup():
    result = plan_navigation_start(source(), 110, 97, 105)
    assert result['target_spawn_frame'] == 99
    assert result['expected_target_first_frame'] == 100
    assert result['expected_candidate_callback_count'] == 11


def test_rejects_missing_history_and_unavailable_setup():
    value = source()
    value['trace_events'].pop(2)
    with pytest.raises(ValueError, match='unsupported GPS'):
        plan_navigation_start(value, 110, 97, 105)
    with pytest.raises(ValueError, match='outside'):
        plan_navigation_start(source(), 110, 100, 105)
