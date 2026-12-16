"""Join a real event window to its same-run trace for reconstruction experiments.

This bundle preserves observations and requests; it does not assert that the
instrumented mutation paths are exhaustive or that a checkpoint is restorable.
"""
import hashlib
import math
import json
from dataclasses import asdict

from .benchmark_submitted_control_audit import audit_submitted_control_prefix

SCHEMA = 'feedback-benchmark-event-source-v1'


def load_event_source_bundle(store, anchor_id, records, world_frames, settings, trace_digest):
    """Verify one stored event and join it to an already-read closed trace."""
    from .benchmark_window_audit import audit_benchmark_window
    report = audit_benchmark_window(store, anchor_id, verify_artifacts=True)
    if not report['consecutive'] or not report['artifact_digests_verified'] or not report['preflight_candidate_matches_anchor']:
        raise ValueError('event window or candidate validation failed')
    anchor = store.get(anchor_id)
    trigger = store.get(anchor.trigger_id)
    collection_run = store.get(trigger.run_id)
    window = store.get(report['window_id'])
    frames = [store.get(frame_id) for frame_id in window.frame_ids]
    preflight = json.loads(store.read_artifact(trigger.artifacts['checkpoint_preflight']))
    bundle = build_event_source_bundle(records, world_frames, settings, anchor, trigger, window,
                                       frames, preflight, trace_digest, collection_run=collection_run)
    bundle['window_records'] = [asdict(frame) for frame in frames]
    bundle['anchor_record'] = asdict(anchor)
    bundle['trigger_record'] = asdict(trigger)
    bundle['window_record'] = asdict(window)
    return bundle


def emit_collection_run_binding(trace, capture, route_index, repetition):
    """Record the collection run generated for this traced benchmark route."""
    run = capture.recorder.run_data
    if (not isinstance(run.id, str) or not run.id or not isinstance(run.round_id, str) or not run.round_id or
            type(route_index) is not int or type(repetition) is not int):
        raise ValueError('invalid collection run binding')
    trace.emit('feedback_collection_run', run_id=run.id, round_id=run.round_id,
               route_index=route_index, repetition=repetition)


def collection_run_link(records, settings, run_id):
    """Validate an explicit trace-to-run link, retaining legacy status if absent."""
    bindings = [r for r in records if r.get('kind') == 'feedback_collection_run']
    if not bindings:
        return {'status': 'legacy_unbound', 'run_id': run_id}
    if len(bindings) != 1:
        raise ValueError('trace has multiple collection run bindings')
    binding = bindings[0]
    if (not isinstance(binding.get('run_id'), str) or not binding['run_id'] or
            not isinstance(binding.get('round_id'), str) or not binding['round_id'] or
            binding['run_id'] != run_id or type(binding.get('route_index')) is not int or
            type(binding.get('repetition')) is not int or
            binding['route_index'] != settings.get('route_index') or
            binding['repetition'] != settings.get('repetition')):
        raise ValueError('trace collection run binding does not match event or settings')
    return {'status': 'verified', 'run_id': run_id, 'round_id': binding['round_id'],
            'route_index': binding['route_index'], 'repetition': binding['repetition']}


def validate_stored_collection_run(run_link, settings, collection_run):
    """Check a recorded binding against the persisted collection-run record."""
    if run_link.get('status') != 'verified':
        raise ValueError('trace has no verified collection run binding')
    if (collection_run is None or collection_run.kind != 'collection_run' or collection_run.id != run_link['run_id'] or
            collection_run.round_id != run_link['round_id'] or
            not isinstance(collection_run.route, dict) or not isinstance(collection_run.scenario, dict) or
            not isinstance(collection_run.simulator, dict) or
            collection_run.route.get('index') != run_link['route_index'] or
            collection_run.route.get('repetition') != run_link['repetition'] or
            not isinstance(settings.get('scenario'), str) or not settings['scenario'] or
            not isinstance(settings.get('map'), str) or not settings['map'] or
            collection_run.scenario.get('name') != settings.get('scenario') or
            collection_run.simulator.get('map') != settings.get('map') or
            type(collection_run.simulator.get('fixed_delta_seconds')) not in (int, float) or
            type(settings.get('fixed_delta_seconds')) not in (int, float) or
            not math.isfinite(settings['fixed_delta_seconds']) or settings['fixed_delta_seconds'] <= 0 or
            not math.isclose(collection_run.simulator['fixed_delta_seconds'], settings['fixed_delta_seconds'],
                             abs_tol=1e-9, rel_tol=0)):
        raise ValueError('trace binding does not match stored collection run')


def build_event_source_bundle(records, world_frames, settings, anchor, trigger, window, frames, preflight, trace_sha256,
                              collection_run=None):
    if (anchor.kind != 'anchor' or trigger.kind != 'trigger' or window.kind != 'event_window' or
            anchor.trigger_id != trigger.id or window.trigger_id != trigger.id or window.status != 'complete'):
        raise ValueError('event records are not a complete linked window')
    run_link = collection_run_link(records, settings, trigger.run_id)
    if run_link['status'] == 'verified':
        validate_stored_collection_run(run_link, settings, collection_run)
    if not isinstance(trace_sha256, str) or len(trace_sha256) != 64:
        raise ValueError('invalid trace digest')
    if not frames or [frame.id for frame in frames] != window.frame_ids or any(
            frame.run_id != trigger.run_id for frame in frames):
        raise ValueError('window frame identities do not match')
    if any(b.frame_number != a.frame_number + 1 for a, b in zip(frames, frames[1:])):
        raise ValueError('event window contains frame gaps')
    audit = audit_submitted_control_prefix(records, world_frames, frames[-1].frame_number)
    if not audit['valid']:
        raise ValueError('submitted-control trace is incomplete or inconsistent through the event window')
    audit['scope'] += '; source prefix through window end only'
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
    return {'schema': SCHEMA, 'trace_sha256': trace_sha256, 'settings': settings, 'trace_run_link': run_link,
            'run_id': trigger.run_id, 'anchor_id': anchor.id, 'trigger_id': trigger.id,
            'window_id': window.id, 'first_frame': first, 'window_start_frame': window_start,
            'candidate_frame': anchor_frame, 'trigger_frame': trigger_frame, 'window_end_frame': window_end,
            'preflight': preflight, 'ticks': ticks, 'trace_events': events,
            'trace_control_audit': audit, 'replayable': False,
            'limitations': ['trace event order and frame observations are not atomic',
                'control audit covers only the prefix through the window end; later trace events are observational',
                'actor spawn, destruction and Traffic Manager mutations are not fully intercepted',
                'scenario worker, provider, sensor and hidden simulator state are not reconstructed',
                'image bytes remain in the separately verified feedback store'] +
                (['legacy trace lacks a recorded collection run association'] if run_link['status'] == 'legacy_unbound' else [])}
