from types import SimpleNamespace

import pytest

from feedback_pipeline.navigation_checkpoint_replay import compare_navigation, load_navigation_frames


def nav(frame):
    return {'GPS': {'frame': frame, 'values': [1., 2., 3.]},
            'IMU': {'frame': frame, 'values': [0.] * 7},
            'SPEED': {'frame': frame, 'values': [1.]}}


def test_load_requires_frame_alignment_and_finite_sensor_values():
    frame = SimpleNamespace(frame_number=10, policy_context={'navigation': nav(10)})
    assert load_navigation_frames([frame])[0]['GPS'] == [1., 2., 3.]
    frame.policy_context['navigation']['IMU']['frame'] = 9
    with pytest.raises(ValueError, match='unsynchronized'):
        load_navigation_frames([frame])
    frame.policy_context['navigation'] = nav(10)
    frame.policy_context['navigation']['GPS']['values'][0] = float('nan')
    with pytest.raises(ValueError, match='invalid'):
        load_navigation_frames([frame])


def test_sensor_differences_are_checked_against_per_component_tolerances():
    source = [load_navigation_frames([SimpleNamespace(frame_number=10,
               policy_context={'navigation': nav(10)})])[0]]
    replay = [{'GPS': [1., 2., 3.], 'IMU': [0.] * 7, 'SPEED': [1.]}]
    assert compare_navigation(source, replay)['exact']
    replay[0]['GPS'][2] += .01
    result = compare_navigation(source, replay)
    assert not result['accepted']
    assert result['first_difference']['sensor'] == 'GPS'
    assert result['first_difference']['component'] == 2
    assert not compare_navigation(source, [{'GPS': [1., 2., 3.], 'IMU': [1e-6] + [0.] * 6,
                                            'SPEED': [1.]}])['exact']
