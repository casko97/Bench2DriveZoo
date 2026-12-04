"""Restricted actor-membership inputs to _update_road_actors, not a checkpoint."""
from types import SimpleNamespace

from .background_speed_state import _actor_id, capture_speed_state, restore_speed_state


def capture_road_membership(behavior):
    def actor_ids(actors):
        if not isinstance(actors, list):
            raise ValueError('actor membership must be a list')
        return [_actor_id(actor) for actor in actors]

    if not isinstance(behavior._road_dict, dict):
        raise ValueError('road membership must be a mapping')
    lanes = []
    for key, source in behavior._road_dict.items():
        if not isinstance(key, str):
            raise ValueError('lane key must be a string')
        lanes.append({'lane_key': key, 'actor_ids': actor_ids(source.actors)})
    return {'version': 1, 'lanes': lanes,
            'stopped_actor_ids': actor_ids(behavior._scenario_stopped_actors),
            'stopped_back_actor_ids': actor_ids(behavior._scenario_stopped_back_actors),
            'speed_state': capture_speed_state(behavior)}


def restore_road_membership(behavior, state, actors_by_source_id):
    """Restore only fields consumed by the membership part of one road update.

    Sources are synthetic shells holding actor lists, not actual road sources.
    All validation precedes changes to the supplied behavior.
    """
    keys = {'version', 'lanes', 'stopped_actor_ids', 'stopped_back_actor_ids', 'speed_state'}
    if not isinstance(state, dict) or set(state) != keys or type(state['version']) is not int or state['version'] != 1:
        raise ValueError('invalid road membership fields or version')
    if not isinstance(state['lanes'], list) or not isinstance(actors_by_source_id, dict):
        raise ValueError('invalid road lanes or actor mapping')
    resolved, targets = {}, {}

    def resolve(ident):
        if type(ident) is not int or ident < 0 or ident not in actors_by_source_id:
            raise ValueError('invalid or missing actor mapping')
        if ident not in resolved:
            actor = actors_by_source_id[ident]
            target_id = _actor_id(actor)
            if target_id in targets and targets[target_id] != ident:
                raise ValueError('actor mapping is not one-to-one')
            targets[target_id], resolved[ident] = ident, actor
        return resolved[ident]

    def actors(ids):
        if not isinstance(ids, list):
            raise ValueError('actor membership must be a list')
        return [resolve(ident) for ident in ids]

    lanes = {}
    for lane in state['lanes']:
        if not isinstance(lane, dict) or set(lane) != {'lane_key', 'actor_ids'}:
            raise ValueError('invalid lane entry')
        key = lane['lane_key']
        if not isinstance(key, str) or key in lanes:
            raise ValueError('invalid or duplicate lane key')
        lanes[key] = SimpleNamespace(actors=actors(lane['actor_ids']))
    stopped = actors(state['stopped_actor_ids'])
    stopped_back = actors(state['stopped_back_actor_ids'])
    speed = state['speed_state']
    if not isinstance(speed, dict) or not isinstance(speed.get('actors'), list):
        raise ValueError('invalid speed state')
    for entry in speed['actors']:
        if not isinstance(entry, dict) or 'source_actor_id' not in entry:
            raise ValueError('invalid speed actor entry')
        resolve(entry['source_actor_id'])
    temporary = SimpleNamespace()
    restore_speed_state(temporary, speed, resolved)
    # Distinct IDs must not refer to equal keys even with unusual proxy types.
    if len(set(resolved.values())) != len(resolved):
        raise ValueError('actor mapping aliases equal actor proxies')
    behavior._road_dict = lanes
    behavior._scenario_stopped_actors = stopped
    behavior._scenario_stopped_back_actors = stopped_back
    behavior._actors_speed_perc = temporary._actors_speed_perc
    behavior._ego_target_speed = temporary._ego_target_speed
    behavior._scenario_max_speed = temporary._scenario_max_speed
