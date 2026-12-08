from copy import deepcopy
from types import SimpleNamespace

import pytest

from feedback_pipeline.controlled_continuation_replay import ControlledContinuationReplay


class TrafficManager:
    def __init__(self):
        self.calls = []

    def set_desired_speed(self, actor, speed):
        self.calls.append((actor.id, speed))


def example():
    frame = {'events': [], 'control': {'throttle': .2}, 'tm_settings': [],
             'speed_updates': [{'label': 'traffic_new', 'speed': 17.}], 'batch_aux_speed': 12.}
    tm, traffic, auxiliary = TrafficManager(), SimpleNamespace(id=1), SimpleNamespace(id=2)
    return ControlledContinuationReplay(tm, traffic, auxiliary, [frame]), tm, traffic, auxiliary, frame


def test_uses_recorded_speeds_and_control_in_order():
    replay, tm, traffic, auxiliary, frame = example()
    replay.begin_tick(0)
    replay.set_desired_speed(traffic, 17.)
    replay.set_desired_speed(auxiliary, 12.)
    replay.finish_tick()
    assert replay.control(0) == frame['control']
    assert tm.calls == [(1, 17.), (2, 12.)]
    with pytest.raises(ValueError):
        replay.begin_tick(1)


@pytest.mark.parametrize('which', ['order', 'speed', 'missing', 'unsupported'])
def test_rejects_mismatched_or_incomplete_road_calls(which):
    replay, tm, traffic, auxiliary, frame = example()
    if which == 'unsupported':
        replay.frames[0] = deepcopy(frame)
        replay.frames[0]['events'] = [{'action': 'destroy'}]
        with pytest.raises(ValueError):
            replay.begin_tick(0)
        return
    replay.begin_tick(0)
    with pytest.raises(ValueError):
        if which == 'order':
            replay.set_desired_speed(auxiliary, 12.)
        elif which == 'speed':
            replay.set_desired_speed(traffic, 18.)
        else:
            replay.set_desired_speed(traffic, 17.)
            replay.finish_tick()
