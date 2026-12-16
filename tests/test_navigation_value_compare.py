import pytest
from feedback_pipeline.navigation_value_compare import compare_navigation_values


def test_compare_and_reject_misaligned_frame():
    source = [{'frame_number': 10, 'policy_context': {'sensor_values': {
        'GPS': {'frame': 10, 'value': [1., 2., 3.]}, 'IMU': {'frame': 10, 'value': [0.]*7}}}}]
    target = [{'original_source_frame': 10, 'target_frame': 20, 'navigation': {
        'GPS': {'frame': 20, 'values': [1., 2., 3.]}, 'IMU': {'frame': 20, 'values': [0.]*7}}}]
    result = compare_navigation_values(source, target, 10)
    assert result['exact_matches'] == {'GPS': 1, 'IMU': 1}
    target[0]['navigation']['GPS']['frame'] = 19
    with pytest.raises(ValueError, match='GPS'):
        compare_navigation_values(source, target, 10)
