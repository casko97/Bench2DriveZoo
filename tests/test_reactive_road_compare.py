from copy import deepcopy
import pytest
from feedback_pipeline.reactive_road_compare import summarize


def test_summarize_detects_first_difference_and_maximum_errors():
    state = {key: [0., 0., 0.] for key in ('location', 'rotation', 'velocity', 'angular_velocity', 'acceleration')}
    row = {'states': {'expert': deepcopy(state), 'traffic': deepcopy(state)},
           'desired_speed': 20., 'traffic_control': {'throttle': .5, 'brake': 0., 'steer': 0.},
           'provider': {'expert': 1}, 'center_distance_m': 10.}
    reference, replay = [deepcopy(row), deepcopy(row)], [deepcopy(row), deepcopy(row)]
    assert summarize(reference, replay)['exact'] is True
    replay[1]['states']['traffic']['location'][1] = .25
    replay[1]['traffic_control']['brake'] = .3
    replay[1]['desired_speed'] = 21.
    replay[1]['provider']['expert'] = 2
    result = summarize(reference, replay)
    assert result['first_difference'] == 2
    assert result['max_absolute_difference']['traffic']['location'] == .25
    assert result['traffic_control_max_difference'] == .3
    assert result['desired_speed_max_difference'] == 1.
    assert result['provider_exact_frames'] == 1
    with pytest.raises(ValueError, match='nonzero'):
        summarize([], [])
