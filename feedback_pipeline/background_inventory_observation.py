"""Read selected real BackgroundBehavior state; not a restorable checkpoint.

All ordering is retained. Reads are not locked against the scenario worker,
actor IDs are episode-local, and CARLA/TM hidden state is outside this view.
"""
import hashlib
import json
import math

SCALARS = ('_ego_state', '_ego_key', '_route_index', '_route_length', '_route_buffer',
           '_road_checker_index', '_road_front_vehicles', '_road_back_vehicles',
           '_road_extra_front_actors', '_road_spawn_dist', '_road_extra_space',
           '_base_min_radius', '_base_max_radius', '_min_radius', '_max_radius', '_detection_dist',
           '_active_road_sources', '_opposite_route_index', '_opposite_spawn_dist',
           '_opposite_sources_dist', '_active_opposite_sources', '_scenario_max_speed',
           '_scenario_junction_entry', '_scenario_junction_entry_distance', '_scenario_removed_lane',
           '_scenario_remove_lane_offset', '_ego_target_speed', '_vehicle_lane_change',
           '_vehicle_lights', '_vehicle_leading_distance', '_vehicle_offset')
MAX_ITEMS = 2048


def _scalar(value):
    if value is None or type(value) in (str, bool, int):
        return value
    if type(value) is float and math.isfinite(value):
        return value
    raise ValueError('unsupported or non-finite background scalar')


def _items(value):
    values = list(value)
    if len(values) > MAX_ITEMS:
        raise ValueError('background observation exceeds collection limit')
    return values


def _actor(actor):
    ident = getattr(actor, 'id', None)
    if type(ident) is not int or ident < 0:
        raise ValueError('background actor has invalid ID')
    return ident


def _waypoint(wp):
    if wp is None or wp == '':
        return None
    result = {key: _scalar(getattr(wp, key)) for key in ('road_id', 'section_id', 'lane_id', 's')}
    loc, rot = wp.transform.location, wp.transform.rotation
    result['location'] = [_scalar(float(getattr(loc, k))) for k in ('x', 'y', 'z')]
    result['rotation'] = [_scalar(float(getattr(rot, k))) for k in ('pitch', 'yaw', 'roll')]
    return result


def _source(source):
    return {'waypoint': _waypoint(source.wp), 'actors': [_actor(x) for x in _items(source.actors)],
            'active': _scalar(source.active), 'entry_lane_waypoint': _waypoint(source.entry_lane_wp),
            'previous_lane_keys': [_scalar(x) for x in _items(source.previous_lane_keys)]}


def _junction(junction):
    fields = ('id', 'route_entry_index', 'route_exit_index', 'entry_lane_keys', 'exit_lane_keys',
              'route_entry_keys', 'route_exit_keys', 'opposite_entry_keys', 'opposite_exit_keys',
              'stop_non_route_entries', 'clear_middle', 'inactive_entry_keys', 'inactive_exit_keys')
    result = {}
    for key in fields:
        value = getattr(junction, key)
        result[key] = [_scalar(x) for x in _items(value)] if isinstance(value, list) else _scalar(value)
    result['junction_ids'] = [_scalar(x.id) for x in _items(junction.junctions)]
    result['entry_waypoints'] = [_waypoint(x) for x in _items(junction.entry_wps)]
    result['exit_waypoints'] = [_waypoint(x) for x in _items(junction.exit_wps)]
    result['entry_directions'] = {k: [_scalar(x) for x in _items(v)] for k, v in junction.entry_directions.items()}
    result['exit_directions'] = {k: [_scalar(x) for x in _items(v)] for k, v in junction.exit_directions.items()}
    result['entry_sources'] = [_source(x) for x in _items(junction.entry_sources)]
    result['exit_dict'] = [{'key': _scalar(k), 'actors': [_actor(x) for x in _items(v['actors'])],
                            'max_actors': _scalar(v['max_actors']), 'ref_waypoint': _waypoint(v['ref_wp']),
                            'max_distance': _scalar(v['max_distance'])} for k, v in _items(junction.exit_dict.items())]
    result['actor_dict'] = [{'actor_id': _actor(k), 'state': _scalar(v['state']),
                             'exit_lane_key': _scalar(v['exit_lane_key']),
                             'at_oppo_entry_lane': _scalar(v['at_oppo_entry_lane'])}
                            for k, v in _items(junction.actor_dict.items())]
    return result


def observe_background_fields(node):
    """Capture selected state, preserving list and mapping iteration order."""
    scalars = {key: _scalar(getattr(node, key)) for key in SCALARS}
    route = {'waypoints': [_waypoint(w) for w in _items(node._route)],
             'options': [str(x) for x in _items(node._route_options)],
             'accum_dist': [_scalar(x) for x in _items(node._accum_dist)]}
    route_hash = hashlib.sha256(json.dumps(route, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()
    rng = node._rng.get_state()
    if len(rng) != 5:
        raise ValueError('unsupported random state')
    rng_state = {'algorithm': str(rng[0]), 'keys': [int(x) for x in _items(rng[1])],
                 'position': int(rng[2]), 'has_gauss': int(rng[3]), 'cached_gaussian': _scalar(float(rng[4]))}
    return {'schema': 'feedback-background-observation-v1', 'scalars': scalars,
            'ego_waypoint': _waypoint(node._ego_wp), 'route_sha256': route_hash, 'random_state': rng_state,
            'road_sources': [{'key': _scalar(k), 'source': _source(v)} for k, v in _items(node._road_dict.items())],
            'opposite_sources': [_source(x) for x in _items(node._opposite_sources)],
            'junctions': [_junction(x) for x in _items(node._junctions)],
            'active_junctions': [_junction(x) for x in _items(node._active_junctions)],
            'all_actors': [_actor(x) for x in _items(node._all_actors)],
            'opposite_actors': [_actor(x) for x in _items(node._opposite_actors)],
            'stopped_actors': [_actor(x) for x in _items(node._scenario_stopped_actors)],
            'stopped_back_actors': [_actor(x) for x in _items(node._scenario_stopped_back_actors)],
            'speed_percentages': [{'actor_id': _actor(k), 'percentage': _scalar(v)}
                                  for k, v in _items(node._actors_speed_perc.items())],
            'fake_junction_ids': [_scalar(x) for x in _items(node._fake_junction_ids)],
            'fake_lane_pair_keys': [[_scalar(y) for y in _items(x)] for x in _items(node._fake_lane_pair_keys)]}
