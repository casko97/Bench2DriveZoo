from types import SimpleNamespace
import pytest
from feedback_pipeline.rolling_event_selection import select_event_window


def test_selects_checkpoint_after_event_without_predetermining_anchor():
    frames = [SimpleNamespace(frame_number=i, simulation_time_seconds=i * .05) for i in range(20)]
    window, history, anchor, trigger = select_event_window(frames, 7, 11, 3, 8)
    assert [frame.frame_number for frame in window] == list(range(4, 16))
    assert [frame.frame_number for frame in history] == [4, 5, 6]
    assert anchor.frame_number == 7 and trigger.frame_number == 11


def test_rejects_missing_history_gaps_and_trigger_outside_window():
    frames = [SimpleNamespace(frame_number=i, simulation_time_seconds=i * .05) for i in range(10)]
    with pytest.raises(ValueError, match='insufficient'):
        select_event_window(frames, 1, 3, 2, 4)
    with pytest.raises(ValueError, match='insufficient'):
        select_event_window(frames, 2, 7, 1, 4)
    with pytest.raises(ValueError, match='precedes'):
        select_event_window(frames, 4, 3, 1, 4)
    with pytest.raises(ValueError, match='consecutive'):
        select_event_window(frames[:4] + frames[5:], 3, 6, 1, 4)


def test_rejects_time_regression():
    frames = [SimpleNamespace(frame_number=i, simulation_time_seconds=float(i)) for i in range(5)]
    frames[3].simulation_time_seconds = 1.0
    with pytest.raises(ValueError, match='timestamps'):
        select_event_window(frames, 1, 2, 1, 3)
