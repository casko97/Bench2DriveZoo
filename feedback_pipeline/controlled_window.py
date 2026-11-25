"""Bounds for the controlled VAD checkpoint experiment."""


def validate_window_ticks(warmup, lookback, post_anchor, history=0):
    if (any(type(value) is not int for value in (warmup, lookback, post_anchor, history)) or
            not 1 <= warmup <= 20 or not 0 <= history <= warmup or not 1 <= lookback <= post_anchor <= 100):
        raise ValueError('require 1 <= warmup <= 20, 0 <= history <= warmup and 1 <= lookback <= post-anchor <= 100')
