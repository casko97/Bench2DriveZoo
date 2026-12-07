"""Classify a controlled visual marker using calibrated reference images."""
import numpy as np


def analyze(images, expected, calibration_per_state=6, max_lag=3):
    n = len(images)
    if n != len(expected) or n <= 2 * calibration_per_state or calibration_per_state < 3:
        raise ValueError('invalid calibration or sequence length')
    if expected[:calibration_per_state] != [0] * calibration_per_state or expected[calibration_per_state:2*calibration_per_state] != [1] * calibration_per_state:
        raise ValueError('expected stable reference blocks')
    array = np.asarray(images, dtype=np.uint8)
    if array.ndim != 4 or array.shape[-1] != 3 or any(type(value) is not int or value not in (0, 1) for value in expected):
        raise ValueError('invalid marker observations')
    # Ignore the first transition frame of each calibration block.
    ref0 = np.median(array[1:calibration_per_state].astype(np.float32), axis=0)
    ref1 = np.median(array[calibration_per_state + 1:2*calibration_per_state].astype(np.float32), axis=0)
    difference = np.abs(ref0 - ref1).mean(axis=2)
    mask = difference >= 15.
    if int(mask.sum()) < 100:
        raise ValueError('calibration did not isolate a visible marker')
    values = array.astype(np.float32)
    distance0 = np.abs(values[:, mask, :] - ref0[mask]).mean(axis=(1, 2))
    distance1 = np.abs(values[:, mask, :] - ref1[mask]).mean(axis=(1, 2))
    # Equal scores are explicitly ambiguous instead of being assigned a side.
    predicted = [None if abs(float(a - b)) < 1. else int(b < a) for a, b in zip(distance0, distance1)]
    start = 2 * calibration_per_state
    scored = []
    for i in range(start, n):
        scored.append({'index': i, 'expected': expected[i], 'predicted': predicted[i],
                       'reference0_mean_error': float(distance0[i]), 'reference1_mean_error': float(distance1[i])})
    lags = {}
    for lag in range(-max_lag, max_lag + 1):
        pairs = [(predicted[i], expected[i + lag]) for i in range(start, n)
                 if 0 <= i + lag < n and predicted[i] is not None]
        lags[str(lag)] = {'comparable': len(pairs), 'matches': sum(a == b for a, b in pairs)}
    return {'calibration_mask_pixels': int(mask.sum()), 'scored_frames': len(scored),
            'unambiguous_frames': sum(row['predicted'] is not None for row in scored),
            'same_frame_matches': sum(row['predicted'] == row['expected'] for row in scored),
            'lag_comparisons': lags, 'frames': scored}
