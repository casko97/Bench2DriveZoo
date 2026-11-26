"""Validate and load a restricted, recorded VAD checkpoint source."""
import json

def load_vad_source(store, anchor_id, ticks, camera_names, *, allow_mixed_source=False):
    if type(ticks) is not int or ticks < 1 or not camera_names or len(set(camera_names)) != len(camera_names):
        raise ValueError('positive ticks and unique camera names are required')
    anchor = store.get(anchor_id)
    if (anchor.kind != 'anchor' or anchor.status != 'pending' or
            anchor.metadata.get('replay_verified') is not True or
            not anchor.metadata.get('replay_verification_scope', '').startswith('controlled VAD anchor reconstructed') or
            not {'simulator_checkpoint', 'dense_route'} <= set(anchor.artifacts)):
        raise ValueError('expected a verified controlled VAD anchor and dense route')
    trigger = store.get(anchor.trigger_id)
    run = store.get(trigger.run_id)
    training = store.get(run.round_id)
    if not training.policy_checkpoint.get('sha256') or not training.configuration.get('config_sha256'):
        raise ValueError('source VAD checkpoint or configuration identity is missing')
    scope = training.configuration.get('scope', '')
    mixed = training.configuration.get('source_mode') == 'vad_replay_then_manual'
    if mixed:
        if not allow_mixed_source or not scope.startswith('controlled mixed-policy source'):
            raise ValueError('manual-override source requires explicit opt-in')
    elif not scope.startswith('controlled real VAD source'):
        raise ValueError('anchor is not from the controlled VAD source')
    if training.configuration.get('source_mode') == 'vad_standalone_lane_criterion':
        details = trigger.evidence.get('details', {})
        if (trigger.evidence.get('source') != 'OUTSIDE_ROUTE_LANES_INFRACTION' or
                not isinstance(details, dict) or details.get('synthetic')):
            raise ValueError('standalone criterion source requires a real lane criterion event')
    windows = [store.get(i) for i in store.list_ids('event_window')]
    windows = [window for window in windows if window.trigger_id == trigger.id]
    if len(windows) != 1 or windows[0].status != 'complete':
        raise ValueError('expected one complete source window')
    all_frames = [store.get(frame_id) for frame_id in windows[0].frame_ids]
    frame_ids = [frame.id for frame in all_frames]
    if (anchor.frame_id not in frame_ids or trigger.frame_id not in frame_ids or
            any(frame.run_id != run.id or frame.status in ('failed', 'rejected') for frame in all_frames) or
            any(b.frame_number != a.frame_number + 1 or b.simulation_time_seconds <= a.simulation_time_seconds
                for a, b in zip(all_frames, all_frames[1:]))):
        raise ValueError('source window or requested continuation is invalid')
    anchor_index = frame_ids.index(anchor.frame_id)
    if frame_ids[:anchor_index] != anchor.observation_history or frame_ids.index(trigger.frame_id) < anchor_index:
        raise ValueError('source history or trigger does not match the anchor')
    history, frames = all_frames[:anchor_index], all_frames[anchor_index:]
    if len(frames) < ticks + 1:
        raise ValueError('source window or requested continuation is invalid')
    for frame in history + frames[:ticks + 1]:
        if (any(name not in frame.artifacts or frame.metadata.get('sensor_frames', {}).get(name) != frame.frame_number
                for name in camera_names) or 'sampled_simulation' not in frame.policy_context or
                not isinstance(frame.policy_context.get('action_for_next_tick'), dict)):
            raise ValueError('source observations are incomplete or unsynchronized')
    recipe = json.loads(store.read_artifact(anchor.artifacts['simulator_checkpoint']))
    route_data = json.loads(store.read_artifact(anchor.artifacts['dense_route']))
    return anchor, trigger, training, history, frames[:ticks + 1], recipe, route_data

