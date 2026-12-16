"""Guarded experiment restoring a lane criterion with no prior infraction event.

The caller must hold scenario and tick ownership. This does not restore an
episode, validate its actor mapping, or authorize a PDM takeover.
"""
import hashlib
import math
from pathlib import Path
import sys

from .background_inventory_observation import _waypoint
from .scenario_tree_state_observation import lane_route_digest

CRITERIA_SOURCE_SHA256 = 'fc31bd5aef6f4e6eaa3691d221b8ac5dfaa3611ab7716689fd00c0d0002b481f'


def _finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def _matches_waypoint(actual, expected):
    if actual is None:
        return False
    observed = _waypoint(actual)
    if any(observed[key] != expected[key] for key in ('road_id', 'section_id', 'lane_id')):
        return False
    if abs(observed['s'] - expected['s']) > .05 or math.dist(observed['location'], expected['location']) > .05:
        return False
    return max(abs((x-y+180) % 360-180) for x, y in zip(observed['rotation'], expected['rotation'])) <= .1


def restore_fresh_event_lane_criterion(node, state, *, source_path, actor_mapping, board, location_factory):
    """Restore selected fields only after validating all supported conditions."""
    source_path = Path(source_path)
    if hashlib.sha256(source_path.read_bytes()).hexdigest() != CRITERIA_SOURCE_SHA256:
        raise ValueError('unrecognized benchmark criteria source')
    cls = type(node)
    module = sys.modules.get(cls.__module__)
    if (cls.__name__ != 'OutsideRouteLanesTest' or
            cls.__module__ != 'srunner.scenariomanager.scenarioatomics.atomic_criteria' or
            not getattr(module, '__file__', None) or Path(module.__file__).resolve() != source_path.resolve()):
        raise ValueError('unsupported lane criterion identity')
    keys = {'actor_id', 'route_index', 'route_length', 'route_transform_sha256', 'outside_lane_active',
            'wrong_lane_active', 'wrong_direction_active', 'last_road_id', 'last_lane_id', 'last_ego_waypoint',
            'total_distance', 'wrong_distance', 'test_status', 'actual_value', 'event_count', 'traffic_event',
            'wrong_direction_switch'}
    if (not isinstance(state, dict) or set(state) != keys or state['traffic_event'] is not None or
            type(state['event_count']) is not int or state['event_count'] != 0 or
            not _finite(state['wrong_distance']) or state['wrong_distance'] != 0 or
            not _finite(state['actual_value']) or state['actual_value'] != 0):
        raise ValueError('prior lane infraction events are not supported')
    source_id, target_id = state.get('actor_id'), getattr(node.actor, 'id', None)
    if (type(source_id) is not int or type(target_id) is not int or not isinstance(actor_mapping, dict) or
            any(type(a) is not int or type(b) is not int or a < 0 or b < 0 for a, b in actor_mapping.items()) or
            actor_mapping.get(source_id) != target_id or len(set(actor_mapping.values())) != len(actor_mapping)):
        raise ValueError('ego actor mapping does not match')
    if (node._traffic_event is not None or node.events or node._current_index != 0 or
            node._total_distance != 0 or node._wrong_distance != 0 or node.actual_value != 0 or node.test_status != 'INIT'):
        raise ValueError('target criterion has prior history')
    index, length = state.get('route_index'), state.get('route_length')
    if (type(index) is not int or type(length) is not int or not 0 <= index < length or
            length != node._route_length or length != len(node._route_transforms) or
            state.get('route_transform_sha256') != lane_route_digest(node._route_transforms)):
        raise ValueError('lane criterion route differs')
    total = state.get('total_distance')
    if not _finite(total) or total < 0:
        raise ValueError('invalid accumulated distance')
    flags = ('outside_lane_active', 'wrong_lane_active', 'wrong_direction_active')
    if any(type(state.get(name)) is not bool for name in flags):
        raise ValueError('invalid lane criterion flags')
    if state.get('test_status') not in ('INIT', 'RUNNING', 'SUCCESS', 'ACCEPTABLE', 'FAILURE'):
        raise ValueError('invalid lane criterion status')
    for key in ('last_road_id', 'last_lane_id'):
        if state.get(key) is not None and type(state[key]) is not int:
            raise ValueError('invalid prior lane identity')
    switch = state.get('wrong_direction_switch')
    key = 'AC_SwitchWrongDirectionTest'
    if (not isinstance(switch, dict) or set(switch) != {'present', 'value'} or
            type(switch['present']) is not bool or type(switch['value']) not in (bool, type(None)) or
            {'present': key in board.__dict__, 'value': board.__dict__.get(key)} != switch):
        raise ValueError('wrong-direction blackboard differs')
    wp = state.get('last_ego_waypoint')
    if (not isinstance(wp, dict) or set(wp) != {'road_id', 'section_id', 'lane_id', 's', 'location', 'rotation'} or
            any(type(wp[k]) is not int for k in ('road_id', 'section_id', 'lane_id')) or not _finite(wp['s']) or
            any(not isinstance(wp[k], list) or len(wp[k]) != 3 or not all(_finite(v) for v in wp[k])
                for k in ('location', 'rotation'))):
        raise ValueError('invalid saved lane waypoint')
    location = location_factory(*wp['location'])
    resolved = node._map.get_waypoint(location)
    if not _matches_waypoint(resolved, wp):
        resolved = node._map.get_waypoint_xodr(wp['road_id'], wp['lane_id'], wp['s'])
    if not _matches_waypoint(resolved, wp):
        raise ValueError('saved lane waypoint cannot be resolved')
    # All checks finish before changing the criterion. No event or blackboard
    # entry is created; states with prior lane events remain unsupported.
    node._current_index = index
    node._total_distance = float(total)
    node._outside_lane_active = state['outside_lane_active']
    node._wrong_lane_active = state['wrong_lane_active']
    node._wrong_direction_active = state['wrong_direction_active']
    node._last_road_id = state['last_road_id']
    node._last_lane_id = state['last_lane_id']
    node._last_ego_waypoint = resolved
    node.test_status = state['test_status']
    return {'scope': 'controlled lane criterion restoration without prior event; diagnostic only',
            'training_ready': False, 'source_actor_id': source_id, 'target_actor_id': target_id,
            'route_transform_sha256': state['route_transform_sha256'],
            'limitations': ['scenario, tick and blackboard stability are caller responsibilities',
                'actor mapping and map identity require external validation',
                'prior lane events are unsupported', 'not an accepted simulator reconstruction']}
