"""Compare sampled, estimated GNSS residual sequences without assuming equal age."""
import math


def rank_residual_lags(source, target, max_lag=60, min_overlap=15):
    if type(max_lag) is not int or max_lag < 0 or type(min_overlap) is not int or min_overlap < 1:
        raise ValueError('invalid lag search bounds')
    for rows in (source, target):
        if not isinstance(rows, dict) or any(type(k) is not int or not isinstance(v, (list, tuple)) or
                len(v) != 3 or any(not math.isfinite(x) for x in v) for k, v in rows.items()):
            raise ValueError('invalid residual series')
    results = []
    for lag in range(-max_lag, max_lag + 1):
        frames = sorted(frame for frame in source if frame + lag in target)
        if len(frames) < min_overlap:
            continue
        errors = [[source[frame][i] - target[frame + lag][i] for i in range(3)] for frame in frames]
        results.append({'lag_frames': lag, 'samples': len(frames),
                        'horizontal_rms_stddev': math.sqrt(sum(x*x+y*y for x, y, _ in errors) / (2*len(errors))),
                        'altitude_rms_stddev': math.sqrt(sum(z*z for _, _, z in errors) / len(errors))})
    if not results:
        raise ValueError('insufficient residual overlap')
    return sorted(results, key=lambda row: (row['horizontal_rms_stddev'], row['lag_frames']))
