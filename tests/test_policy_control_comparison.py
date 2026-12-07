import math

import pytest

from feedback_pipeline.policy_control_comparison import compare_policy_controls


def test_compares_aligned_policy_commands():
    source = [{'steer': .1, 'throttle': .5, 'brake': 0.}, {'steer': .2, 'throttle': 0., 'brake': .2}]
    expert = [{'steer': .1, 'throttle': .5, 'brake': 0.}, {'steer': -.1, 'throttle': .1, 'brake': 0.}]
    result = compare_policy_controls(source, expert)
    assert result['paired_ticks'] == 2
    assert result['first_different_tick'] == 2
    assert result['max_absolute_difference']['steer'] == pytest.approx(.3)
    assert result['braking_ticks_over_0_05'] == {'source': 1, 'expert': 0}


@pytest.mark.parametrize('bad', [float('nan'), math.inf, True, 2., None])
def test_rejects_invalid_commands(bad):
    valid = {'steer': 0., 'throttle': 0., 'brake': 0.}
    with pytest.raises(ValueError):
        compare_policy_controls([valid], [{**valid, 'throttle': bad}])


def test_rejects_unpaired_commands():
    with pytest.raises(ValueError):
        compare_policy_controls([{'steer': 0., 'throttle': 0., 'brake': 0.}], [])
