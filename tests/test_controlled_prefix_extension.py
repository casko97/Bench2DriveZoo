from copy import deepcopy

import pytest

from feedback_pipeline.controlled_prefix_extension import extend_prefix


def test_extends_event_free_tail_without_mutating_original():
    original = {'actors': ['ego'], 'frames': [{'events': [{'action': 'spawn'}], 'control': {'brake': 1.}},
                                               {'events': [], 'control': {'throttle': .4}}]}
    before = deepcopy(original)
    result = extend_prefix(original, 5)
    assert original == before
    assert result['frames'][-5:] == [{'events': [], 'control': {'throttle': .4}}] * 5
    result['frames'][-1]['control']['throttle'] = 0.
    assert result['frames'][-2]['control']['throttle'] == .4


@pytest.mark.parametrize('count', [-1, 21, True, 1.5])
def test_rejects_invalid_tick_count(count):
    with pytest.raises(ValueError):
        extend_prefix({'frames': [{'events': [], 'control': {}}]}, count)


def test_rejects_tail_with_mutation():
    with pytest.raises(ValueError, match='event-free'):
        extend_prefix({'frames': [{'events': [{'action': 'destroy'}], 'control': {}}]}, 1)
