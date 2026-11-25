import pytest
from feedback_pipeline.controlled_window import validate_window_ticks


def test_accepts_bounded_longer_source_and_rejects_invalid_windows():
    validate_window_ticks(20, 20, 60, 20)
    validate_window_ticks(1, 100, 100)
    for values in ((0, 1, 1), (21, 1, 1), (1, 0, 1), (1, 3, 2), (1, 1, 101), (True, 1, 1), (1, 1, 1, 2), (1, 1, 1, -1)):
        with pytest.raises(ValueError):
            validate_window_ticks(*values)
