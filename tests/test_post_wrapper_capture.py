import pytest

from feedback_pipeline.post_wrapper_capture import PostWrapperCapture


def test_capture_separates_policy_snapshot_from_mutated_wrapper_return():
    recorded = []
    coordinator = PostWrapperCapture(lambda *args: recorded.append(args))
    command = {'steer': 0.3, 'manual_gear_shift': True}

    def wrapper():
        coordinator.prepare({'camera': 1}, [], dict(command))
        command['manual_gear_shift'] = False
        return command

    assert coordinator.call(wrapper) is command
    assert recorded[0][2]['manual_gear_shift'] is True
    assert recorded[0][3]['manual_gear_shift'] is False
    assert coordinator.pending is None


def test_failed_wrapper_discards_pending_and_next_call_can_succeed():
    coordinator = PostWrapperCapture(lambda *args: None)

    def broken():
        coordinator.prepare({}, [], {})
        raise ValueError('wrapper failed')

    with pytest.raises(ValueError, match='wrapper failed'):
        coordinator.call(broken)
    assert coordinator.pending is None
    with pytest.raises(RuntimeError, match='did not invoke'):
        coordinator.call(lambda: None)
    def good():
        coordinator.prepare({}, [], {})
        return 1
    assert coordinator.call(good) == 1


def test_repeated_policy_steps_are_rejected():
    coordinator = PostWrapperCapture(lambda *args: None)
    def wrapper():
        coordinator.prepare({}, [], {})
        coordinator.prepare({}, [], {})
    with pytest.raises(RuntimeError, match='multiple policy steps'):
        coordinator.call(wrapper)
    assert coordinator.pending is None
