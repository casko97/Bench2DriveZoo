import pytest
from feedback_pipeline.gnss_sequence_alignment import rank_residual_lags


def test_identifies_shift_using_frame_numbers():
    source = {i: [float(i*i), float(i%3), 0.] for i in range(20)}
    target = {i-3: value for i, value in source.items()}
    best = rank_residual_lags(source, target, max_lag=5, min_overlap=15)[0]
    assert best['lag_frames'] == -3 and best['samples'] == 20
    assert best['horizontal_rms_stddev'] == 0.


def test_rejects_bad_data_and_insufficient_overlap():
    with pytest.raises(ValueError, match='invalid residual'):
        rank_residual_lags({1: [0., float('nan'), 0.]}, {})
    with pytest.raises(ValueError, match='insufficient'):
        rank_residual_lags({1: [0., 0., 0.]}, {1: [0., 0., 0.]}, min_overlap=2)
