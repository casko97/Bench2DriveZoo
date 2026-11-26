"""Inventory recorded anchor evidence without claiming checkpoint compatibility."""
from collections import Counter


def inventory_anchor(store, anchor_id):
    anchor = store.get(anchor_id)
    if anchor.kind != 'anchor':
        raise ValueError('expected an anchor')
    trigger = store.get(anchor.trigger_id)
    frame = store.get(anchor.frame_id)
    run = store.get(frame.run_id)
    round_data = store.get(run.round_id)
    windows = [store.get(key) for key in store.list_ids('event_window')]
    windows = [window for window in windows if window.trigger_id == trigger.id]
    if len(windows) != 1:
        raise ValueError('expected exactly one window for the trigger')
    window = windows[0]
    frames = [store.get(key) for key in window.frame_ids]
    if not frames or anchor.frame_id not in window.frame_ids:
        raise ValueError('anchor frame is not recorded in its window')
    if any(item.run_id != frame.run_id for item in frames):
        raise ValueError('window contains frames from another run')
    previous = None
    observed_appearances = observed_disappearances = 0
    for item in frames:
        current = {actor['id'] for actor in item.actor_states if 'id' in actor}
        if previous is not None:
            observed_appearances += len(current - previous)
            observed_disappearances += len(previous - current)
        previous = current
    counts = Counter(actor.get('type', '<unknown>') for actor in frame.actor_states)
    config = round_data.configuration
    sensor_specs = config.get('sensors', [])
    window_config = config.get('window', {})
    return {
        'scope': 'recorded anchor evidence only; not a CARLA checkpoint preflight',
        'anchor_id': anchor.id, 'run_id': run.id, 'window_id': window.id,
        'window_status': window.status, 'trigger_type': trigger.trigger_type,
        'trigger_source': trigger.evidence.get('source'),
        'anchor_frame': frame.frame_number, 'anchor_time_seconds': frame.simulation_time_seconds,
        'window_frames': len(frames),
        'recording_radius_m': window_config.get('actor_radius_m'),
        'map': run.simulator.get('map'), 'fixed_delta_seconds': run.simulator.get('fixed_delta_seconds'),
        'seeds': run.seeds,
        'ego_state_fields': sorted(frame.ego_state),
        'nearby_actor_count': len(frame.actor_states), 'nearby_actor_types': dict(sorted(counts.items())),
        'nearby_traffic_light_count': len(frame.traffic_lights),
        'actor_state_fields': sorted(set().union(*(set(actor) for actor in frame.actor_states))),
        'traffic_light_state_fields': sorted(set().union(*(set(light) for light in frame.traffic_lights))),
        'configured_sensors': [{'id': spec.get('id'), 'type': spec.get('type')}
                               for spec in sensor_specs],
        'camera_artifacts_at_anchor': sorted(frame.artifacts),
        'policy_context_fields': sorted(frame.policy_context),
        'simulator_checkpoint_present': 'simulator_checkpoint' in anchor.artifacts,
        'replay_verified': anchor.metadata.get('replay_verified') is True,
        'window_actor_appearances': observed_appearances,
        'window_actor_disappearances': observed_disappearances,
        'limitations': [
            'Actor counts and observed appearances are radius-limited snapshots; boundary crossings and missed reads are not spawn or destruction events.',
            'The recording does not establish all actors, active controllers, Traffic Manager configuration or state, or scenario behavior-tree state.',
            'The event window does not contain the full episode prefix or prove the actual applied-control history.',
            'Sensor definitions and observations do not serialize sensor queues or hidden sensor state.',
            'No result from this inventory asserts that a native checkpoint can be captured or restored.'
        ]}
