"""Bounds for the controlled VAD checkpoint experiment."""


def validate_window_ticks(warmup, lookback, post_anchor):
    if (any(type(value) is not int for value in (warmup, lookback, post_anchor)) or
            not 1 <= warmup <= 20 or not 1 <= lookback <= post_anchor <= 100):
        raise ValueError('require 1 <= warmup <= 20 and 1 <= lookback <= post-anchor <= 100')
