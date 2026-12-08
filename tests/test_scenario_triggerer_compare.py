import copy
import pytest

from feedback_pipeline.scenario_triggerer_compare import summarize_continuations


def row(x, triggered):
    return {'triggerer_status': 'RUNNING',
            'triggerer_state': {'blackboard': {'a': False, 'b': True, 'c': True},
                                'triggered_scenarios': triggered},
            'physics': {'states': {'expert': {'location': [x, 0, 0]}}}, 'provider': {'location': x}}


def test_comparison_distinguishes_physics_and_triggerer_mismatch():
    source = [row(0, ['a']), row(1, ['a', 'b', 'c'])]
    target = copy.deepcopy(source)
    target[1]['physics']['states']['expert']['location'][0] = 1.25
    target[0]['triggerer_state']['blackboard']['a'] = True
    result = summarize_continuations(source, target, ['a', 'b', 'c'])
    assert result['triggerer_equal_frames'] == result['physics_equal_frames'] == 1
    assert result['provider_equal_frames'] == 2
    assert result['max_expert_position_error_m'] == .25
    assert not result['completed_first_scenario_remained_inactive']
    assert result['both_future_scenarios_triggered']


def test_comparison_rejects_missing_or_unaligned_frames():
    with pytest.raises(ValueError, match='nonempty'):
        summarize_continuations([], [], ['a', 'b', 'c'])
    with pytest.raises(ValueError, match='equal lengths'):
        summarize_continuations([row(0, ['a'])], [], ['a', 'b', 'c'])
