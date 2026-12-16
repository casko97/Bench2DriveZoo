from types import SimpleNamespace

import pytest
from feedback_pipeline.event_window_stop import StopAfterCompleteWindow


def test_stop_requires_single_trigger_and_a_saved_or_lost_window():
    with pytest.raises(ValueError, match='mode once'):
        StopAfterCompleteWindow(SimpleNamespace(global_mode='multiple'))
    with pytest.raises(ValueError, match='enabled trigger'):
        StopAfterCompleteWindow(SimpleNamespace(global_mode='once', policies={'collision': SimpleNamespace(mode='disabled')}))
    stop = StopAfterCompleteWindow(SimpleNamespace(global_mode='once', policies={'collision': SimpleNamespace(mode='once')}))
    assert not stop.ready(None)
    capture = SimpleNamespace(recorder=SimpleNamespace(completed_window_count=0, failed_window_count=0))
    assert not stop.ready(capture)
    capture.recorder.completed_window_count = 1
    assert stop.ready(capture)
    capture.recorder.completed_window_count, capture.recorder.failed_window_count = 0, 1
    assert stop.ready(capture)
