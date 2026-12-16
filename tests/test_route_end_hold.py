from enum import Enum
from types import SimpleNamespace

from feedback_pipeline.event_window_stop import StopAfterCompleteWindow
from feedback_pipeline.route_end_hold import RouteEndHold

Status = Enum('Status', 'RUNNING SUCCESS FAILURE')


def hold(needed, limit=5):
    messages = []
    return RouteEndHold(lambda: needed[0], limit, Status, messages.append), messages


def test_route_ends_normally_without_an_event():
    h, messages = hold([False])
    assert h.update(None, Status.RUNNING, completion=True) == Status.RUNNING
    assert h.update(None, Status.SUCCESS, completion=True) == Status.SUCCESS and not messages


def test_end_is_postponed_until_the_event_is_saved():
    needed = [True]
    h, messages = hold(needed)
    assert h.update(None, Status.FAILURE) == Status.FAILURE  # Leaving the route before its end still counts.
    assert h.update(None, Status.SUCCESS, completion=True) == Status.RUNNING
    assert h.update(None, Status.FAILURE) == Status.RUNNING  # Beyond the end it is expected.
    needed[0] = False
    assert h.update(None, Status.SUCCESS, completion=True) == Status.SUCCESS and len(messages) == 1


def test_postponing_is_limited_and_reset():
    h, _ = hold([True], limit=2)
    results = [h.update(None, Status.SUCCESS, completion=True) for _ in range(3)]
    assert results == [Status.RUNNING, Status.RUNNING, Status.SUCCESS]
    h.reset()
    assert h.update(None, Status.SUCCESS, completion=True) == Status.RUNNING


def test_waiting_only_between_event_and_saved_window():
    monitor = SimpleNamespace(global_mode='once', policies={'c': SimpleNamespace(mode='once')}, _emitted_reasons=set())
    stop = StopAfterCompleteWindow(monitor)
    capture = SimpleNamespace(recorder=SimpleNamespace(completed_window_count=0, failed_window_count=0))
    assert not stop.waiting(capture) and not stop.waiting(None)
    monitor._emitted_reasons.add('c')
    assert stop.waiting(capture)
    capture.recorder.completed_window_count = 1
    assert not stop.waiting(capture)
