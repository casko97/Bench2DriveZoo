"""Experimental inputs for one road-speed calculation, not a scenario checkpoint."""
from types import SimpleNamespace

from .background_speed_state import _actor_id, _number


def _vector(value, fields):
    return [_number(getattr(value, name), name) for name in fields]


def _transform(value):
    return {'location': _vector(value.location, ('x', 'y', 'z')),
            'rotation': _vector(value.rotation, ('pitch', 'yaw', 'roll'))}


def capture_road_speed_inputs(behavior, actor, location, multiplier, ego_velocity):
    """Capture inputs to _set_road_actor_speed after its caller chose an actor."""
    if type(behavior._scenario_junction_entry) is not bool:
        raise ValueError('junction entry must be boolean')
    return {'version': 1, 'source_actor_id': _actor_id(actor),
            'actor_location': _vector(location, ('x', 'y', 'z')),
            'route_transform': _transform(behavior._route[behavior._route_index].transform),
            'ego_waypoint_transform': _transform(behavior._ego_wp.transform),
            'min_radius': _number(behavior._min_radius, 'min radius'),
            'max_radius': _number(behavior._max_radius, 'max radius'),
            'junction_entry': behavior._scenario_junction_entry,
            'junction_entry_distance': _number(behavior._scenario_junction_entry_distance, 'junction distance'),
            'ego_target_speed': _number(behavior._ego_target_speed, 'ego target speed'),
            'ego_velocity': _number(ego_velocity, 'ego velocity'),
            'multiplier': _number(multiplier, 'multiplier')}


def build_road_speed_probe(state, behavior_class, carla_module, ego_actor):
    """Build a synthetic behavior and location; caller supplies provider velocity.

    Does not mutate an existing live behavior or install the provider cache.
    """
    keys = {'version', 'source_actor_id', 'actor_location', 'route_transform', 'ego_waypoint_transform',
            'min_radius', 'max_radius', 'junction_entry', 'junction_entry_distance', 'ego_target_speed',
            'ego_velocity', 'multiplier'}
    if not isinstance(state, dict) or set(state) != keys or type(state['version']) is not int or state['version'] != 1:
        raise ValueError('invalid road-speed input fields or version')
    if type(state['source_actor_id']) is not int or state['source_actor_id'] < 0:
        raise ValueError('invalid source actor ID')
    if type(state['junction_entry']) is not bool:
        raise ValueError('junction entry must be boolean')

    def vector(value, name):
        if not isinstance(value, list) or len(value) != 3:
            raise ValueError('{} must have three values'.format(name))
        return [_number(item, name) for item in value]

    def transform(value):
        if not isinstance(value, dict) or set(value) != {'location', 'rotation'}:
            raise ValueError('invalid transform')
        location = vector(value['location'], 'location')
        rotation = vector(value['rotation'], 'rotation')
        return carla_module.Transform(carla_module.Location(*location), carla_module.Rotation(*rotation))

    actor_location = carla_module.Location(*vector(state['actor_location'], 'actor location'))
    route = transform(state['route_transform'])
    ego_waypoint = transform(state['ego_waypoint_transform'])
    values = {key: _number(state[key], key) for key in ('min_radius', 'max_radius', 'junction_entry_distance',
                                                        'ego_target_speed', 'ego_velocity', 'multiplier')}
    behavior = object.__new__(behavior_class)
    behavior._route = [SimpleNamespace(transform=route)]
    behavior._route_index = 0
    behavior._ego_wp = SimpleNamespace(transform=ego_waypoint)
    behavior._ego_actor = ego_actor
    behavior._min_radius, behavior._max_radius = values['min_radius'], values['max_radius']
    behavior._scenario_junction_entry = state['junction_entry']
    behavior._scenario_junction_entry_distance = values['junction_entry_distance']
    behavior._ego_target_speed = values['ego_target_speed']
    behavior._actors_speed_perc = {}
    return behavior, actor_location, values['multiplier'], values['ego_velocity']
