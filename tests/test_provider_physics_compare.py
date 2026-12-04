from copy import deepcopy
import pytest
from feedback_pipeline.provider_physics_compare import compare


def test_comparison_distinguishes_vehicle_provider_and_control_differences():
    original = {key: [0., 0., 0.] for key in ('location', 'rotation', 'velocity', 'angular_velocity', 'acceleration')}
    original.update(control={'steer': 0.}, provider={'velocity': 1.})
    restored = deepcopy(original)
    assert compare(original, restored)['exact'] is True
    restored['location'][1] = .125
    restored['provider']['velocity'] = 1.01
    restored['control']['steer'] = .1
    result = compare(original, restored)
    assert result['exact'] is False
    assert result['max_absolute_difference']['location'] == .125
    assert result['provider_equal'] is False
    assert result['control_equal'] is False


def test_rejects_incomplete_vectors():
    original = {key: [0., 0., 0.] for key in ('location', 'rotation', 'velocity', 'angular_velocity', 'acceleration')}
    original.update(control={}, provider={})
    restored = deepcopy(original)
    restored['location'] = [0., 0.]
    with pytest.raises(ValueError, match='invalid sampled vector'):
        compare(original, restored)
