"""Experimental portable subset of BackgroundBehavior speed bookkeeping.

This does not capture or restore a complete ScenarioRunner behavior, simulator,
or Traffic Manager. It must not be used to approve a production checkpoint.
"""
import math


def _number(value, name):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError('{} must be a finite number'.format(name))
    return value


def _actor_id(actor):
    ident = actor.id
    if type(ident) is not int or ident < 0:
        raise ValueError('actor ID must be a nonnegative integer')
    return ident


def capture_speed_state(behavior):
    """Capture the ordered inputs read by BackgroundBehavior._set_actors_speed."""
    if not isinstance(behavior._actors_speed_perc, dict):
        raise ValueError('speed percentages must be an ordered mapping')
    actors, seen = [], set()
    for actor, percentage in behavior._actors_speed_perc.items():
        ident = _actor_id(actor)
        if ident in seen:
            raise ValueError('duplicate source actor ID')
        seen.add(ident)
        actors.append({'source_actor_id': ident, 'percentage': _number(percentage, 'percentage')})
    return {'version': 1, 'ego_target_speed': _number(behavior._ego_target_speed, 'ego target speed'),
            'scenario_max_speed': _number(behavior._scenario_max_speed, 'scenario max speed'),
            'actors': actors}


def restore_speed_state(behavior, state, actors_by_source_id):
    """Apply this subset after validating every input and actor correspondence.

    A source ID is from the captured episode, and maps to the target episode's
    actor proxy. A validated mapping does not establish semantic identity or
    simulator compatibility; the caller must establish those independently.
    """
    if not isinstance(state, dict) or set(state) != {'version', 'ego_target_speed', 'scenario_max_speed', 'actors'}:
        raise ValueError('invalid speed state fields')
    if type(state['version']) is not int or state['version'] != 1:
        raise ValueError('unsupported speed state version')
    target_speed = _number(state['ego_target_speed'], 'ego target speed')
    maximum = _number(state['scenario_max_speed'], 'scenario max speed')
    if not isinstance(state['actors'], list) or not isinstance(actors_by_source_id, dict):
        raise ValueError('invalid speed actors or actor mapping')
    resolved, source_ids, target_ids = [], set(), set()
    for item in state['actors']:
        if not isinstance(item, dict) or set(item) != {'source_actor_id', 'percentage'}:
            raise ValueError('invalid speed actor entry')
        source_id = item['source_actor_id']
        if type(source_id) is not int or source_id < 0 or source_id in source_ids:
            raise ValueError('invalid or duplicate source actor ID')
        source_ids.add(source_id)
        if source_id not in actors_by_source_id:
            raise ValueError('missing actor mapping for {}'.format(source_id))
        actor = actors_by_source_id[source_id]
        target_id = _actor_id(actor)
        if target_id in target_ids:
            raise ValueError('actor mapping is not one-to-one')
        target_ids.add(target_id)
        resolved.append((actor, _number(item['percentage'], 'percentage')))
    # Validate hashability and target uniqueness before touching the behavior.
    percentages = dict(resolved)
    if len(percentages) != len(resolved):
        raise ValueError('actor mapping aliases equal actor proxies')
    behavior._actors_speed_perc = percentages
    behavior._ego_target_speed = target_speed
    behavior._scenario_max_speed = maximum
