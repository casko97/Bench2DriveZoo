"""Restricted ScenarioRunner provider cache experiment, not a simulator checkpoint."""
from .background_speed_state import _actor_id, _number


def _vector(value, fields):
    return [_number(getattr(value, name), name) for name in fields]


def _location(value):
    return None if value is None else _vector(value, ('x', 'y', 'z'))


def _transform(value):
    return None if value is None else {'location': _location(value.location),
                                       'rotation': _vector(value.rotation, ('pitch', 'yaw', 'roll'))}


def _entry(mapping, actor_id):
    matches = [actor for actor in mapping if _actor_id(actor) == actor_id]
    if len(matches) != 1:
        raise ValueError('provider actor {} is missing or ambiguous'.format(actor_id))
    return matches[0]


def capture_provider_cache(provider, actor_ids):
    """Capture selected registered actors under the provider's update lock."""
    if not isinstance(actor_ids, list) or any(type(i) is not int or i < 0 for i in actor_ids):
        raise ValueError('actor IDs must be a list of nonnegative integers')
    if len(set(actor_ids)) != len(actor_ids):
        raise ValueError('duplicate actor IDs')
    rows = []
    with provider._lock:
        for ident in actor_ids:
            v = _entry(provider._actor_velocity_map, ident)
            l = _entry(provider._actor_location_map, ident)
            t = _entry(provider._actor_transform_map, ident)
            rows.append({'source_actor_id': ident,
                         'velocity': _number(provider._actor_velocity_map[v], 'velocity'),
                         'location': _location(provider._actor_location_map[l]),
                         'transform': _transform(provider._actor_transform_map[t])})
    return {'version': 1, 'actors': rows}


def restore_provider_cache(provider, state, actors_by_source_id, carla_module):
    """Restore only existing mapped cache entries, validating before writing.

    The provider lock excludes its tick updater, but its getters do not use that
    lock, so concurrent readers can still observe intermediate assignments.
    """
    if (not isinstance(state, dict) or set(state) != {'version', 'actors'} or
            type(state['version']) is not int or state['version'] != 1 or
            not isinstance(state['actors'], list) or not isinstance(actors_by_source_id, dict)):
        raise ValueError('invalid provider cache state')

    def vector(value, name):
        if not isinstance(value, list) or len(value) != 3:
            raise ValueError('{} must contain three numbers'.format(name))
        return [_number(item, name) for item in value]

    def location(value):
        return None if value is None else carla_module.Location(*vector(value, 'location'))

    def transform(value):
        if value is None:
            return None
        if not isinstance(value, dict) or set(value) != {'location', 'rotation'} or value['location'] is None:
            raise ValueError('invalid transform')
        return carla_module.Transform(location(value['location']),
                                      carla_module.Rotation(*vector(value['rotation'], 'rotation')))

    converted, seen_source, seen_target = [], set(), set()
    for row in state['actors']:
        if not isinstance(row, dict) or set(row) != {'source_actor_id', 'velocity', 'location', 'transform'}:
            raise ValueError('invalid provider cache actor entry')
        source_id = row['source_actor_id']
        if type(source_id) is not int or source_id < 0 or source_id in seen_source:
            raise ValueError('invalid or duplicate source actor ID')
        if source_id not in actors_by_source_id:
            raise ValueError('missing actor mapping')
        target_id = _actor_id(actors_by_source_id[source_id])
        if target_id in seen_target:
            raise ValueError('actor mapping is not one-to-one')
        seen_source.add(source_id)
        seen_target.add(target_id)
        converted.append((target_id, _number(row['velocity'], 'velocity'), location(row['location']),
                          transform(row['transform'])))
    with provider._lock:
        assignments = []
        for target_id, velocity, loc, trans in converted:
            assignments.append((_entry(provider._actor_velocity_map, target_id),
                                _entry(provider._actor_location_map, target_id),
                                _entry(provider._actor_transform_map, target_id), velocity, loc, trans))
        for v, l, t, velocity, loc, trans in assignments:
            provider._actor_velocity_map[v] = velocity
            provider._actor_location_map[l] = loc
            provider._actor_transform_map[t] = trans
