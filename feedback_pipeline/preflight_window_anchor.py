"""Align a benchmark observation window to a diagnostic preflight candidate."""
import json
import hashlib
import math

PREFLIGHT_HISTORY_SECONDS = 1.0
PREFLIGHT_CONTINUATION_SECONDS = 3.0


def select_preflight_window_anchor(preflight, report_bytes, frames, trigger_frame, trigger_time, window_reason,
                                   history_seconds=PREFLIGHT_HISTORY_SECONDS,
                                   continuation_seconds=PREFLIGHT_CONTINUATION_SECONDS):
    def failed(reason):
        return {'status': 'failed', 'reason': reason, 'checkpoint_capture_allowed': False}

    if not isinstance(preflight, dict) or preflight.get('status') != 'sampled' or preflight.get('checkpoint_capture_allowed') is not False:
        return failed('no valid diagnostic preflight candidate')
    if not isinstance(report_bytes, bytes) or hashlib.sha256(report_bytes).hexdigest() != preflight.get('sha256'):
        return failed('diagnostic preflight report digest mismatch')
    number = preflight.get('frame')
    candidate_time = preflight.get('simulation_time_seconds')
    event_time = preflight.get('trigger_time_seconds')
    actual = preflight.get('actual_before_seconds')
    values = (candidate_time, event_time, actual, trigger_time, history_seconds, continuation_seconds)
    if (type(number) is not int or number < 0 or type(trigger_frame) is not int or number > trigger_frame or
            any(type(value) not in (int, float) or not math.isfinite(value) for value in values) or
            history_seconds < 0 or continuation_seconds < 0 or actual < 0 or
            abs(event_time - trigger_time) > 1e-6 or abs(event_time - candidate_time - actual) > 1e-6):
        return failed('invalid preflight candidate timing')
    try:
        report = json.loads(report_bytes)
    except (ValueError, TypeError, UnicodeDecodeError):
        return failed('invalid diagnostic preflight report')
    if (not isinstance(report, dict) or report.get('schema') != 'feedback-rolling-checkpoint-preflight-v1' or
            report.get('candidate_frame') != number or report.get('candidate_time_seconds') != candidate_time or
            report.get('checkpoint_capture_allowed') is not False):
        return failed('diagnostic preflight report differs from candidate metadata')
    matches = [index for index, frame in enumerate(frames) if frame.number == number]
    if len(matches) != 1 or abs(frames[matches[0]].time - candidate_time) > 1e-6:
        return failed('diagnostic candidate frame is not present in the event window')
    index = matches[0]
    history = candidate_time - frames[0].time
    continuation = frames[-1].time - candidate_time
    reasons = []
    if window_reason:
        reasons.append('event window incomplete: ' + window_reason)
    if history + 1e-6 < history_seconds:
        reasons.append('insufficient pre-candidate history')
    if continuation + 1e-6 < continuation_seconds:
        reasons.append('insufficient post-candidate continuation')
    return {'status': 'failed' if reasons else 'pending', 'reason': '; '.join(reasons) or None,
            'frame': number, 'simulation_time_seconds': candidate_time,
            'history_seconds': history, 'continuation_seconds': continuation,
            'required_history_seconds': history_seconds, 'required_continuation_seconds': continuation_seconds,
            'checkpoint_capture_allowed': False, 'replay_verified': False}
