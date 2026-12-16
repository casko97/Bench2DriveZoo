"""Guarded restore for an in-route criterion with no prior deviation event."""
import hashlib
import math
from pathlib import Path
import sys

from .outside_route_lanes_restore import CRITERIA_SOURCE_SHA256
from .scenario_tree_state_observation import lane_route_digest


def restore_fresh_in_route_criterion(node, state, *, source_path, actor_mapping, board):
    path = Path(source_path)
    if hashlib.sha256(path.read_bytes()).hexdigest() != CRITERIA_SOURCE_SHA256:
        raise ValueError('unrecognized benchmark criteria source')
    cls = type(node)
    module = sys.modules.get(cls.__module__)
    if (cls.__name__ != 'InRouteTest' or cls.__module__ != 'srunner.scenariomanager.scenarioatomics.atomic_criteria' or
            not getattr(module, '__file__', None) or Path(module.__file__).resolve() != path.resolve()):
        raise ValueError('unsupported in-route criterion identity')
    keys = {'actor_id', 'route_index', 'route_length', 'route_transform_sha256', 'route_distance_at_index',
            'total_route_distance', 'out_route_distance', 'in_safe_route', 'offroad_min', 'offroad_max',
            'test_status', 'actual_value', 'event_count', 'terminate_on_failure', 'in_route_blackboard'}
    if (not isinstance(state, dict) or set(state) != keys or state['event_count'] != 0 or
            type(state['event_count']) is not int or type(state['actual_value']) not in (int, float) or
            not math.isfinite(state['actual_value']) or state['actual_value'] != 0 or
            state['test_status'] not in ('INIT', 'RUNNING') or
            state['in_route_blackboard'] != {'present': True, 'value': True} or
            type(state['in_route_blackboard'].get('value')) is not bool):
        raise ValueError('prior deviation or unsupported in-route state')
    source_id, target_id = state['actor_id'], getattr(node.actor, 'id', None)
    if (type(source_id) is not int or type(target_id) is not int or not isinstance(actor_mapping, dict) or
            any(type(a) is not int or type(b) is not int or a < 0 or b < 0 for a, b in actor_mapping.items()) or
            actor_mapping.get(source_id) != target_id or len(set(actor_mapping.values())) != len(actor_mapping)):
        raise ValueError('in-route ego mapping differs')
    if (node._current_index != 0 or node._out_route_distance != 0 or not node._in_safe_route or
            node.actual_value != 0 or node.test_status != 'INIT' or not isinstance(node.events, list) or node.events or
            'InRoute' not in board.__dict__ or board.__dict__['InRoute'] is not True):
        raise ValueError('target in-route criterion or blackboard is not fresh')
    index, length = state['route_index'], state['route_length']
    if (type(index) is not int or type(length) is not int or not 0 <= index < length or
            length != node._route_length or len(node._route_transforms) != length or
            state['route_transform_sha256'] != lane_route_digest(node._route_transforms) or
            len(node._accum_meters) != length):
        raise ValueError('in-route route differs')
    values = ('route_distance_at_index', 'total_route_distance', 'out_route_distance', 'offroad_min', 'offroad_max')
    if (any(type(state[k]) not in (int, float) or not math.isfinite(state[k]) for k in values) or
            abs(state['route_distance_at_index'] - node._accum_meters[index]) > 1e-8 or
            abs(state['total_route_distance'] - node._accum_meters[-1]) > 1e-8 or
            not 0 <= state['out_route_distance'] <= state['total_route_distance'] or
            state['offroad_min'] != node._offroad_min or state['offroad_max'] != node._offroad_max or
            type(state['in_safe_route']) is not bool or type(state['terminate_on_failure']) is not bool or
            state['terminate_on_failure'] != node._terminate_on_failure):
        raise ValueError('inconsistent in-route configuration or distance')
    node._current_index = index
    node._out_route_distance = float(state['out_route_distance'])
    node._in_safe_route = state['in_safe_route']
    node.test_status = state['test_status']
    return {'scope': 'controlled in-route restore without prior deviation; diagnostic only', 'training_ready': False,
            'source_actor_id': source_id, 'target_actor_id': target_id,
            'route_transform_sha256': state['route_transform_sha256'],
            'limitations': ['construction changes the InRoute blackboard and requires exclusive ownership',
                'source state and scenario/tick ownership require external validation',
                'prior deviation events and complete scenario restoration are unsupported']}
