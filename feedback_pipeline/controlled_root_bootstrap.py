"""Portable bootstrap inputs for one narrowly controlled route-root experiment."""
import copy
import json
import math

SCHEMA = 'controlled-root-bootstrap-v1'
FIELDS = ('x', 'y', 'z', 'pitch', 'yaw', 'roll')


def make_bootstrap(*, map_name, tm_seed, weather, fixed_props, identity, actor_attributes, route, registry):
    points = []
    for transform, option in route:
        if option is not None:
            raise ValueError('controlled route supports only empty road options')
        points.append({**{k: getattr(transform.location, k) for k in ('x', 'y', 'z')},
                       **{k: getattr(transform.rotation, k) for k in ('pitch', 'yaw', 'roll')}})
    triggers = []
    for name, location in registry:
        coords = [location.x, location.y, location.z]
        indices = [i for i, point in enumerate(points) if [point[k] for k in ('x', 'y', 'z')] == coords]
        if len(indices) != 1:
            raise ValueError('trigger location must identify exactly one route point')
        triggers.append({'name': name, 'route_index': indices[0]})
    value = {'schema': SCHEMA, 'map': map_name, 'tm_seed': tm_seed, 'weather': weather,
             'fixed_props': fixed_props, 'identity': identity, 'actor_attributes': actor_attributes,
             'route': points, 'registry': triggers}
    return validate_bootstrap(json.loads(json.dumps(value, allow_nan=False)))


def validate_bootstrap(value):
    if (not isinstance(value, dict) or set(value) != {'schema', 'map', 'tm_seed', 'weather', 'fixed_props',
            'identity', 'actor_attributes', 'route', 'registry'} or value.get('schema') != SCHEMA or
            value.get('map') != 'Town02' or type(value.get('tm_seed')) is not int or value['tm_seed'] != 0 or
            not isinstance(value.get('weather'), dict) or not isinstance(value.get('fixed_props'), list) or
            not isinstance(value.get('identity'), dict) or not isinstance(value.get('actor_attributes'), dict) or
            not isinstance(value.get('route'), list) or len(value['route']) != 13 or
            not isinstance(value.get('registry'), list) or len(value['registry']) != 3):
        raise ValueError('invalid controlled root bootstrap')
    if (set(value['actor_attributes']) != {'expert', 'traffic', 'traffic_new'} or
            any(not isinstance(item, dict) for item in value['actor_attributes'].values())):
        raise ValueError('invalid bootstrap actor attributes')
    for point in value['route']:
        if (not isinstance(point, dict) or set(point) != set(FIELDS) or
                any(type(point[field]) not in (int, float) or not math.isfinite(point[field]) for field in FIELDS)):
            raise ValueError('invalid controlled route point')
    names = []
    for trigger in value['registry']:
        if (not isinstance(trigger, dict) or set(trigger) != {'name', 'route_index'} or
                not isinstance(trigger['name'], str) or not trigger['name'] or
                type(trigger['route_index']) is not int or not 0 <= trigger['route_index'] < len(value['route'])):
            raise ValueError('invalid controlled trigger registry')
        names.append(trigger['name'])
    if len(set(names)) != len(names):
        raise ValueError('duplicate controlled trigger name')
    json.dumps(value, allow_nan=False)
    return copy.deepcopy(value)


def restore_route(bootstrap, transform_factory):
    value = validate_bootstrap(bootstrap)
    route = [(transform_factory(point), None) for point in value['route']]
    registry = [(entry['name'], route[entry['route_index']][0].location) for entry in value['registry']]
    return route, registry
