from types import SimpleNamespace

import pytest
from feedback_pipeline.controlled_root_replay_sink import ControlledRootReplaySink


class Recorder:
    def __init__(self):
        self.calls = []

    def invoke(self, operation, label, arguments, action):
        self.calls.append((operation, label, arguments))
        return action()


def test_sink_checks_order_and_forwards_each_recorded_request_once():
    a, b = SimpleNamespace(id=1), SimpleNamespace(id=2)
    recorder, sent = Recorder(), []
    sink = ControlledRootReplaySink(recorder, SimpleNamespace(set_desired_speed=lambda actor, speed: sent.append((actor.id, speed))),
                                    {'a': a, 'b': b})
    sink.begin_frame([{'label': 'a', 'speed': 10.0}, {'label': 'b', 'speed': 12.0}])
    with pytest.raises(RuntimeError, match='differs'):
        sink.set_desired_speed(b, 12.0)
    assert sent == [] and recorder.calls == []
    sink.set_desired_speed(a, 10.0)
    with pytest.raises(RuntimeError, match='consume'):
        sink.finish_frame()
    sink.set_desired_speed(b, 12.0)
    sink.finish_frame()
    assert sent == [(1, 10.0), (2, 12.0)]
    assert len(recorder.calls) == 2
    sink.begin_frame([])
    sink.finish_frame()


def test_sink_rejects_bad_frames_and_ambiguous_actor_labels():
    actor = SimpleNamespace(id=1)
    sink = ControlledRootReplaySink(Recorder(), SimpleNamespace(set_desired_speed=lambda *args: None), {'a': actor, 'b': actor})
    with pytest.raises(ValueError):
        sink.begin_frame([{'label': 'a', 'speed': float('nan')}])
    sink.begin_frame([{'label': 'a', 'speed': 10.0}])
    with pytest.raises(ValueError):
        sink.begin_frame([])
    with pytest.raises(RuntimeError, match='differs'):
        sink.set_desired_speed(actor, 10.0)
