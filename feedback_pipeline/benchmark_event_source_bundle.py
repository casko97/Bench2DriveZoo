"""Join a real event window to its same-run trace for reconstruction experiments.

This bundle preserves observations and requests; it does not assert that the
instrumented mutation paths are exhaustive or that a checkpoint is restorable.
"""
import hashlib

from .benchmark_submitted_control_audit import audit_submitted_controls

SCHEMA = 'feedback-benchmark-event-source-v1'


def build_event_source_bundle(records, world_frames, settings, anchor, trigger, window, frames, preflight, trace_sha256):
    audit = audit_submitted_controls(records, world_frames)
    if not audit['valid']:
        raise ValueError('submitted-control trace is incomplete or inconsistent')
    if (anchor.kind != 'anchor' or trigger.kind != 'trigger' or window.kind != 'event_window' or
            anchor.trigger_id != trigger.id or window.trigger_id != trigger.id or window.status != 'complete'):
        raise ValueError('event records are not a complete linked window')
    if not isinstance(trace_sha256, str) or len(trace_sha256) != 64:
        raise ValueError('invalid trace digest')
    if not frames or [frame.id for frame in frames] != window.frame_ids or any(
            frame.run_id != trigger.run_id for frame in frames):
        raise ValueError('window frame identities do not match')
    if any(b.frame_number != a.frame_number + 1 for a, b in zip(frames, frames[1:])):
        raise ValueError('event window contains frame gaps')
    if anchor.frame_id not in window.frame_ids or trigger.frame_id not in window.frame_ids:
        raise ValueError('anchor or trigger missing from window')
    anchor_frame = next(frame.frame_number for frame in frames if frame.id == anchor.frame_id)
    trigger_frame = next(frame.frame_number for frame in frames if frame.id == trigger.frame_id)
    if anchor_frame > trigger_frame or preflight.get('candidate_frame') != anchor_frame:
        raise ValueError('candidate does not match the event anchor')
    indexed = {kind: {row['frame']: row for row in records if row.get('kind') == kind}
               for kind in ('observation', 'submitted_control')}
    world = {row['frame']: row for row in world_frames}
    for frame in frames:
        number = frame.frame_number
        if number not in world or number not in indexed['submitted_control'] or number not in indexed['observation']:
            raise ValueError('event window is outside the trace')
        command = indexed['submitted_control'][number]
        if abs(frame.simulation_time_seconds - world[number]['elapsed_seconds']) > 1e-6 or \
                frame.policy_context.get('benchmark_submitted_command') != command['submitted_command'] or \
                frame.policy_context.get('policy_command') != command['policy_command']:
            raise ValueError('event window and trace disagree at frame {}'.format(number))
    window_start, window_end = frames[0].frame_number, frames[-1].frame_number
    first = world_frames[0]['frame']
    ticks = []
    for number in range(first, window_end + 1):
        if number not in world or number not in indexed['submitted_control']:
            raise ValueError('source tick gap at {}'.format(number))
        ticks.append({'frame': number, 'world': world[number], 'observation': indexed['observation'][number],
                      'submitted_control': indexed['submitted_control'][number]})
    # Keep every observed diagnostic event, including unframed and concurrent
    # records. Their recorded sequence is an observation, not an RPC ordering.
    events = [row for row in records if row.get('kind') not in ('frame', 'observation', 'submitted_control')]
    return {'schema': SCHEMA, 'trace_sha256': trace_sha256, 'settings': settings,
            'run_id': trigger.run_id, 'anchor_id': anchor.id, 'trigger_id': trigger.id,
            'window_id': window.id, 'first_frame': first, 'window_start_frame': window_start,
            'candidate_frame': anchor_frame, 'trigger_frame': trigger_frame, 'window_end_frame': window_end,
            'preflight': preflight, 'ticks': ticks, 'trace_events': events,
            'trace_control_audit': audit, 'replayable': False,
            'limitations': ['trace event order and frame observations are not atomic',
                'actor spawn, destruction and Traffic Manager mutations are not fully intercepted',
                'scenario worker, provider, sensor and hidden simulator state are not reconstructed',
                'image bytes remain in the separately verified feedback store']}
