"""Synthetic dense policy-route evidence for the controlled root probe."""
import copy
import math
from .controlled_route import deserialize_dense_route
from .pdm_route_alignment import align_controlled_route

SCHEMA = 'controlled-root-policy-route-v1'
SCOPE = 'synthetic controlled route; not a recovered benchmark route'
ROAD_OPTIONS = {-1, 1, 2, 3, 4, 5, 6}


def make_policy_route(points):
    return validate_policy_route({'schema': SCHEMA, 'scope': SCOPE, 'source_tick': 1, 'points': points})


def validate_policy_route(value):
    if (not isinstance(value, dict) or set(value) != {'schema', 'scope', 'source_tick', 'points'} or
            value.get('schema') != SCHEMA or value.get('scope') != SCOPE or type(value.get('source_tick')) is not int or
            value['source_tick'] != 1 or not isinstance(value.get('points'), list) or
            not 20 <= len(value['points']) <= 10000):
        raise ValueError('invalid controlled policy route')
    for row in value['points']:
        if (not isinstance(row, dict) or set(row) != {'gps', 'road_option', 'location', 'rotation'} or
                type(row['road_option']) is not int or row['road_option'] not in ROAD_OPTIONS):
            raise ValueError('invalid controlled policy route point')
        for name, keys in (('gps', {'lat', 'lon', 'z'}), ('location', {'x', 'y', 'z'}),
                           ('rotation', {'pitch', 'yaw', 'roll'})):
            group = row[name]
            if (not isinstance(group, dict) or set(group) != keys or
                    any(type(item) not in (int, float) or not math.isfinite(item) for item in group.values())):
                raise ValueError('invalid controlled policy route coordinates')
    return copy.deepcopy(value)


def align_policy_route(value, ego_transform, transform_factory, option_factory):
    value = validate_policy_route(value)
    gps, route = deserialize_dense_route(value['points'], transform_factory, option_factory)
    return align_controlled_route(gps, route, ego_transform)


def carla_route_alignment(value, ego_transform, carla):
    from agents.navigation.local_planner import RoadOption
    def transform(location, rotation):
        return carla.Transform(carla.Location(**location), carla.Rotation(**rotation))
    _, _, evidence = align_policy_route(value, ego_transform, transform, RoadOption)
    return evidence
