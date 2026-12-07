import numpy as np
import pytest
from feedback_pipeline.camera_marker_check import analyze


def frame(position):
    result = np.zeros((40, 60, 3), dtype=np.uint8)
    result[5:20, 5 + position * 25:20 + position * 25] = 255
    return result


def test_marker_classifier_identifies_same_frame_and_lagged_observations():
    pattern = [0]*6 + [1]*6 + [0, 1, 1, 0, 1, 0, 0, 1, 0, 1]
    result = analyze([frame(bit) for bit in pattern], pattern)
    assert result['same_frame_matches'] == result['scored_frames']
    delayed = [frame(bit) for bit in pattern[:12] + [pattern[i-1] for i in range(12, len(pattern))]]
    result = analyze(delayed, pattern)
    assert result['lag_comparisons']['-1']['matches'] == result['scored_frames']
    assert result['same_frame_matches'] < result['scored_frames']


def test_marker_classifier_rejects_invisible_marker():
    with pytest.raises(ValueError, match='visible marker'):
        analyze([frame(0) for _ in range(13)], [0]*6 + [1]*6 + [0])
