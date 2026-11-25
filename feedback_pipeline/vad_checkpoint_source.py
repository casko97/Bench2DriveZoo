"""Validate and load a restricted, recorded VAD checkpoint source."""
import json

def load_vad_source(store, anchor_id, ticks, camera_names):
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
    if not training.configuration.get('scope', '').startswith('controlled real VAD source'):
        raise ValueError('anchor is not from the controlled VAD source')
    windows = [store.get(i) for i in store.list_ids('event_window')]
    windows = [window for window in windows if window.trigger_id == trigger.id]
    if len(windows) != 1 or windows[0].status != 'complete':
        raise ValueError('expected one complete source window')
    frames = [store.get(frame_id) for frame_id in windows[0].frame_ids]
    if (len(frames) < ticks + 1 or not frames or frames[0].id != anchor.frame_id or
            trigger.frame_id not in [frame.id for frame in frames] or
            any(frame.run_id != run.id or frame.status in ('failed', 'rejected') for frame in frames) or
            any(b.frame_number != a.frame_number + 1 or b.simulation_time_seconds <= a.simulation_time_seconds
                for a, b in zip(frames, frames[1:]))):
        raise ValueError('source window or requested continuation is invalid')
    for frame in frames[:ticks + 1]:
        if (any(name not in frame.artifacts or frame.metadata.get('sensor_frames', {}).get(name) != frame.frame_number
                for name in camera_names) or 'sampled_simulation' not in frame.policy_context or
                not isinstance(frame.policy_context.get('action_for_next_tick'), dict)):
            raise ValueError('source observations are incomplete or unsynchronized')
    recipe = json.loads(store.read_artifact(anchor.artifacts['simulator_checkpoint']))
    route_data = json.loads(store.read_artifact(anchor.artifacts['dense_route']))
    return anchor, trigger, training, frames[:ticks + 1], recipe, route_data

