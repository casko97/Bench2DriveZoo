"""Capture frame-checked dynamic actor and prop state for a controlled event."""


def _vector(value):
    return [float(value.x), float(value.y), float(value.z)]


def _rotation(value):
    return [float(value.pitch), float(value.yaw), float(value.roll)]


def append_terminal_observation(rows, continuation, camera_source_frame, original_candidate, observe):
    """Record the post-final-control state when it belongs to the event window."""
    if not continuation:
        return False
    last = continuation[-1]
    source = last['source_observed_frame']
    previous = rows[-1]['source_replay_frame'] if rows else None
    if not camera_source_frame - 21 <= source <= camera_source_frame + 60 or (previous is not None and previous >= source):
        return False
    observation = observe()
    if observation.get('frame') != last['target_frame'] or observation.get('end_frame') != last['target_frame']:
        raise ValueError('terminal actor observation differs from final snapshot')
    observation['source_replay_frame'] = source
    observation['original_source_frame'] = original_candidate + source - camera_source_frame
    rows.append(observation)
    return True


def observe_event_actors(world, ego_id):
    snapshot = world.get_snapshot()
    rows, failures = [], []
    for actor in world.get_actors():
        if not actor.type_id.startswith(('vehicle.', 'walker.pedestrian.', 'static.prop.')):
            continue
        try:
            state = snapshot.find(actor.id)
            if state is None:
                raise ValueError('actor absent from world snapshot')
            transform, box = state.get_transform(), actor.bounding_box
            rows.append({'id': int(actor.id), 'type': actor.type_id, 'role': actor.attributes.get('role_name', ''),
                         'location': _vector(transform.location), 'rotation': _rotation(transform.rotation),
                         'velocity': _vector(state.get_velocity()), 'angular_velocity': _vector(state.get_angular_velocity()),
                         'acceleration': _vector(state.get_acceleration()),
                         'bounding_box': {'location': _vector(box.location), 'extent': _vector(box.extent),
                                          'rotation': _rotation(box.rotation)}})
        except (RuntimeError, AttributeError, ValueError) as exc:
            failures.append({'id': int(actor.id), 'type': actor.type_id, 'error': str(exc)})
    rows.sort(key=lambda row: row['id'])
    if len({row['id'] for row in rows}) != len(rows) or sum(row['id'] == ego_id for row in rows) != 1:
        raise ValueError('duplicate or missing ego actor')
    end = world.get_snapshot().frame
    return {'frame': snapshot.frame, 'end_frame': end, 'elapsed_seconds': snapshot.timestamp.elapsed_seconds,
            'ego_id': ego_id, 'actors': rows, 'failures': failures,
            'limitations': ['actor enumeration and box reads are not atomic with the snapshot',
                            'traffic lights and map geometry are not included',
                            'actor identities are episode-local']}
