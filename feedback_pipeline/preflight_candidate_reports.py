"""Validate retained diagnostic candidates against the actual recorded window."""
import hashlib
import json
import math


def select_retained_candidate_reports(value, frames, trigger_frame, trigger_time, *, max_total_bytes=8*1024*1024):
    def failed(reason):
        return [], {'status': 'failed', 'reason': reason, 'checkpoint_capture_allowed': False}
    if (not isinstance(value, dict) or value.get('schema') != 'feedback-retained-preflight-candidates-v1' or
            value.get('history_is_bounded') is not True or value.get('checkpoint_capture_allowed') is not False or
            not isinstance(value.get('samples'), list) or len(value['samples']) > 400 or type(trigger_frame) is not int or
            type(trigger_time) not in (int, float) or not math.isfinite(trigger_time)):
        return failed('invalid retained candidate envelope')
    indexed = {f.number: f for f in frames}
    if len(indexed) != len(frames):
        return failed('duplicate event window frames')
    accepted, prior, total, excluded = [], -1, 0, 0
    for row in value['samples']:
        if not isinstance(row, dict):
            return failed('invalid candidate record')
        n, t, raw = row.get('frame'), row.get('simulation_time_seconds'), row.get('report_bytes')
        if (type(n) is not int or n <= prior or n > trigger_frame or type(t) not in (int, float) or
                not math.isfinite(t) or t > trigger_time + 1e-6 or not isinstance(raw, bytes) or
                hashlib.sha256(raw).hexdigest() != row.get('sha256')):
            return failed('invalid candidate ordering, timing or digest')
        prior = n
        total += len(raw)
        if total > max_total_bytes:
            return failed('candidate reports exceed byte budget')
        try:
            report = json.loads(raw)
        except (ValueError, TypeError, UnicodeDecodeError):
            return failed('candidate report is not valid JSON')
        if (not isinstance(report, dict) or report.get('schema') != 'feedback-rolling-checkpoint-preflight-v1' or
                report.get('candidate_frame') != n or report.get('candidate_time_seconds') != t or
                report.get('checkpoint_capture_allowed') is not False or
                not isinstance(report.get('report'), dict) or report['report'].get('status') != row.get('capability_status')):
            return failed('candidate report differs from metadata')
        if n not in indexed:
            excluded += 1
            continue
        if abs(indexed[n].time - t) > 1e-6:
            return failed('candidate time differs from recorded frame')
        accepted.append(row)
    return accepted, {'status': 'sampled', 'retained_count': len(accepted), 'excluded_outside_window': excluded,
                      'history_is_bounded': True, 'checkpoint_capture_allowed': False}


def load_retained_candidate(store, trigger, number):
    """Load one verified, window-bound diagnostic sample; never accept an anchor."""
    meta = trigger.metadata.get('checkpoint_preflight_candidates')
    if (trigger.kind != 'trigger' or type(number) is not int or not isinstance(meta, dict) or
            meta.get('status') != 'sampled' or meta.get('history_is_bounded') is not True or
            meta.get('checkpoint_capture_allowed') is not False or not isinstance(meta.get('samples'), list) or
            meta.get('retained_count') != len(meta['samples'])):
        raise ValueError('retained candidate metadata unavailable or invalid')
    selected = [s for s in meta['samples'] if isinstance(s, dict) and s.get('frame') == number]
    if len(selected) != 1:
        raise ValueError('retained candidate missing or ambiguous')
    item = selected[0]
    key = 'checkpoint_preflight_candidate_{:010d}'.format(number)
    if item.get('artifact') != key or key not in trigger.artifacts:
        raise ValueError('retained candidate artifact missing')
    raw = store.read_artifact(trigger.artifacts[key])
    if hashlib.sha256(raw).hexdigest() != item.get('sha256'):
        raise ValueError('retained candidate digest mismatch')
    envelope = json.loads(raw)
    if not isinstance(envelope, dict) or type(item.get('simulation_time_seconds')) not in (int, float):
        raise ValueError('retained candidate content invalid')
    windows = [store.get(i) for i in store.list_ids('event_window')]
    windows = [w for w in windows if w.trigger_id == trigger.id]
    frame = store.get('{}:{}'.format(trigger.run_id, number))
    if (len(windows) != 1 or frame.id not in windows[0].frame_ids or frame.kind != 'frame' or
            frame.status in ('failed', 'rejected') or
            frame.run_id != trigger.run_id or frame.frame_number != number or
            envelope.get('schema') != 'feedback-rolling-checkpoint-preflight-v1' or
            envelope.get('candidate_frame') != number or envelope.get('checkpoint_capture_allowed') is not False or
            envelope.get('candidate_time_seconds') != item.get('simulation_time_seconds') or
            abs(frame.simulation_time_seconds - item['simulation_time_seconds']) > 1e-6 or
            not isinstance(envelope.get('report'), dict) or
            envelope['report'].get('status') != item.get('capability_status')):
        raise ValueError('retained candidate does not match window or metadata')
    return frame, raw, envelope
