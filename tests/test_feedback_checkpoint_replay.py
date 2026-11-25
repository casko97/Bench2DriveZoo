import copy

import pytest

from feedback_pipeline.checkpoint_replay import compare_frames


def vehicle():
    xyz = {'x': 1., 'y': 2., 'z': 3.}
    return {'id': 1, 'type': 'vehicle.lincoln.mkz_2020', 'location': xyz.copy(),
            'rotation_degrees': {'pitch': 0., 'yaw': 179., 'roll': 0.},
            'velocity_mps': xyz.copy(), 'acceleration_mps2': xyz.copy(),
            'angular_velocity_degps': xyz.copy()}


def test_compare_reloaded_actor_ids_and_wrapped_angles():
    source = [{'expert': vehicle(), 'traffic': vehicle()}]
    replay = copy.deepcopy(source)
    replay[0]['expert']['id'] = 42
    replay[0]['expert']['rotation_degrees']['yaw'] = -181.
    assert compare_frames(source, replay)['accepted']


def test_detects_divergence_in_each_recorded_vector():
    source = [{'expert': vehicle(), 'traffic': vehicle()}]
    for field, axis in [('location', 'x'), ('rotation_degrees', 'yaw'), ('velocity_mps', 'x'),
                        ('acceleration_mps2', 'x'), ('angular_velocity_degps', 'x')]:
        replay = copy.deepcopy(source)
        replay[0]['traffic'][field][axis] += 1
        result = compare_frames(source, replay)
        assert not result['accepted']
        assert result['first_difference']['field'] == field


def test_rejects_missing_frames_nonfinite_state_and_changed_type():
    row = {'expert': vehicle(), 'traffic': vehicle()}
    with pytest.raises(ValueError):
        compare_frames([row], [])
    altered = copy.deepcopy(row)
    altered['traffic']['velocity_mps']['x'] = float('nan')
    with pytest.raises(ValueError):
        compare_frames([row], [altered])
    altered = copy.deepcopy(row)
    altered['expert']['type'] = 'vehicle.other'
    with pytest.raises(ValueError):
        compare_frames([row], [altered])
