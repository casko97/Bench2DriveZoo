"""Serialize paired dense routes for isolated controlled policy processes."""
import math
import json


def serialize_dense_route(gps_route, world_route):
    if not gps_route or len(gps_route) != len(world_route):
        raise ValueError('GPS and world routes must be nonempty and aligned')
    result = []
    for (coords, gps_option), (transform, world_option) in zip(gps_route, world_route):
        if gps_option.value != world_option.value:
            raise ValueError('GPS and world route commands differ')
        gps = dict(coords)
        location = {key: getattr(transform.location, key) for key in ('x', 'y', 'z')}
        rotation = {key: getattr(transform.rotation, key) for key in ('pitch', 'yaw', 'roll')}
        if (set(gps) != {'lat', 'lon', 'z'} or any(type(value) not in (int, float) or not math.isfinite(value)
                for value in list(gps.values()) + list(location.values()) + list(rotation.values()))):
            raise ValueError('route coordinates are invalid')
        result.append({'gps': gps, 'road_option': int(world_option.value),
                       'location': location, 'rotation': rotation})
    return result


def freeze_control_prefix(prefix):
    """Create an independent JSON-safe control journal for checkpoint capture."""
    if not isinstance(prefix, list) or not prefix or any(not isinstance(row, dict) for row in prefix):
        raise ValueError('control prefix must be a nonempty list of controls')
    return json.loads(json.dumps(prefix, allow_nan=False))


def deserialize_dense_route(rows, transform_factory, option_factory):
    """Restore an aligned route using constructors from the receiving environment."""
    if not isinstance(rows, list) or not rows:
        raise ValueError('serialized route must be a nonempty list')
    validated = []
    for row in rows:
        if not isinstance(row, dict) or set(row) != {'gps', 'road_option', 'location', 'rotation'}:
            raise ValueError('invalid serialized route entry')
        groups = ((row['gps'], {'lat', 'lon', 'z'}), (row['location'], {'x', 'y', 'z'}),
                  (row['rotation'], {'pitch', 'yaw', 'roll'}))
        for values, keys in groups:
            if (not isinstance(values, dict) or set(values) != keys or
                    any(type(value) not in (int, float) or not math.isfinite(value) for value in values.values())):
                raise ValueError('invalid serialized route coordinates')
        if type(row['road_option']) is not int:
            raise ValueError('invalid serialized road option')
        try:
            option = option_factory(row['road_option'])
        except (TypeError, ValueError) as exc:
            raise ValueError('unsupported serialized road option') from exc
        validated.append((dict(row['gps']), dict(row['location']), dict(row['rotation']), option))
    gps_route, world_route = [], []
    for gps, location, rotation, option in validated:
        gps_route.append((gps, option))
        world_route.append((transform_factory(location, rotation), option))
    return gps_route, world_route
