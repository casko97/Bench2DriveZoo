"""Align source evidence to a controlled candidate captured during continuation."""
from .controlled_earlier_replay import prepare_bridge


def select_continuation_candidate(initial, candidate, ticks, rows, observations, controls):
    bridge = prepare_bridge(initial, candidate)
    if (type(ticks) is not int or ticks < 1 or len(bridge['controls']) != ticks or
            not isinstance(rows, list) or not isinstance(observations, list) or not isinstance(controls, list) or
            len(rows) != len(observations) or len(rows) != len(controls) or len(rows) <= ticks or
            bridge['controls'] != controls[:ticks]):
        raise ValueError('continuation candidate does not match the recorded source')
    return rows[ticks:], observations[ticks:], controls[ticks:]
