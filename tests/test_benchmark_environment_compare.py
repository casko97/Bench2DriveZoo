import copy
import pytest
from feedback_pipeline.benchmark_environment_compare import compare_environment
from feedback_pipeline.benchmark_trace import WEATHER_FIELDS


def evidence():
    return {'traffic_lights': [{'type': 'traffic.traffic_light', 'transform': {'location': [1., 2., 3.]},
                                'state': 'Green', 'frozen': False, 'elapsed': 3.}],
            'weather': {key: 0. for key in WEATHER_FIELDS}}


def test_compares_light_state_time_and_weather_without_id_assumptions():
    source = evidence()
    target = copy.deepcopy(source)
    target['traffic_lights'][0].update(state='Red', elapsed=3.5)
    target['weather']['cloudiness'] = 1.
    result = compare_environment(source, target)
    assert len(result['light_differences']) == 1
    assert result['maximum_elapsed_error_seconds'] == .5
    assert result['weather_absolute_errors']['cloudiness'] == 1.


def test_rejects_ambiguous_light_mapping_and_invalid_values():
    source = evidence()
    target = copy.deepcopy(source)
    target['traffic_lights'].append(copy.deepcopy(target['traffic_lights'][0]))
    with pytest.raises(ValueError, match='ambiguous'):
        compare_environment(source, target)
    target = copy.deepcopy(source)
    del target['weather']['cloudiness']
    with pytest.raises(ValueError, match='weather field'):
        compare_environment(source, target)
