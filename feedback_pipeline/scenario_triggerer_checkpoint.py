"""Controlled snapshot of the local ScenarioRunner ScenarioTriggerer subset.

This does not capture an actor, provider cache, scenario worker, or tree state.
Only use when the caller owns the target objects and prevents concurrent updates.
"""
import hashlib
import inspect
import json
import math


SCHEMA = 'feedback-scenario-triggerer-controlled-v1'
MAX_ENTRIES = 100000
SUPPORTED_TYPE = 'srunner.scenariomanager.scenarioatomics.atomic_behaviors.ScenarioTriggerer'
SUPPORTED_UPDATE_SHA256 = '8a5eb4ea82b8d53f9a0dc89efe46d08022c157cfaefb9a0ef4ffa12de08549ab'


def _check_supported(node):
    cls = type(node)
    if '{}.{}'.format(cls.__module__, cls.__qualname__) != SUPPORTED_TYPE:
        raise ValueError('unsupported ScenarioTriggerer type')
    try:
        digest = hashlib.sha256(inspect.getsource(cls.update).encode('utf-8')).hexdigest()
    except (OSError, TypeError) as exc:
        raise ValueError('ScenarioTriggerer source unavailable') from exc
    if digest != SUPPORTED_UPDATE_SHA256 or node.WINDOWS_SIZE != 5:
        raise ValueError('unsupported ScenarioTriggerer update implementation')


def _location(location):
    result = []
    for key in ('x', 'y', 'z'):
        value = getattr(location, key)
        if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value):
            raise ValueError('location coordinates must be finite numbers')
        result.append(float(value))
    return result


def _configuration(node):
    _check_supported(node)
    waypoints = node._waypoints
    entries = node._blackboard_list
    if not 0 < len(waypoints) <= MAX_ENTRIES or len(entries) > MAX_ENTRIES:
        raise ValueError('route or trigger registry exceeds controlled limits')
    if type(node._route_length) is not int or node._route_length != len(waypoints):
        raise ValueError('route length does not match waypoint list')
    distance = node._distance
    if isinstance(distance, bool) or not isinstance(distance, (int, float)) or not math.isfinite(distance) or distance <= 0:
        raise ValueError('trigger distance must be finite and positive')
    registry = []
    names = set()
    for entry in entries:
        if not isinstance(entry, (tuple, list)) or len(entry) != 2 or not isinstance(entry[0], str) or not entry[0]:
            raise ValueError('invalid trigger registry entry')
        if entry[0] in names:
            raise ValueError('duplicate trigger blackboard name')
        names.add(entry[0])
        registry.append({'name': entry[0], 'location': _location(entry[1])})
    locations = [_location(waypoint.location) for waypoint in waypoints]
    raw = json.dumps(locations, separators=(',', ':'), allow_nan=False).encode('utf-8')
    return {'route_length': len(locations), 'route_locations_sha256': hashlib.sha256(raw).hexdigest(),
            'trigger_distance': float(distance), 'registry': registry}


def capture_triggerer(node, blackboard):
    """Capture only fields used by the local ScenarioTriggerer.update()."""
    config = _configuration(node)
    cursor = node._current_index
    if type(cursor) is not int or not 0 <= cursor < config['route_length']:
        raise ValueError('invalid route cursor')
    triggered = node._triggered_scenarios
    names = [entry['name'] for entry in config['registry']]
    if (not isinstance(triggered, list) or any(not isinstance(item, str) or item not in names for item in triggered)
            or len(triggered) != len(set(triggered))):
        raise ValueError('invalid triggered scenario list')
    values = {}
    for name in names:
        value = blackboard.get(name)
        if type(value) is not bool:
            raise ValueError('registered blackboard values must be present booleans')
        values[name] = value
    return {'schema': SCHEMA, 'configuration': config, 'current_index': cursor,
            'triggered_scenarios': list(triggered), 'blackboard': values}


def restore_triggerer(node, blackboard, snapshot):
    """Restore a compatible target in an isolated, single-threaded experiment."""
    if not isinstance(snapshot, dict) or set(snapshot) != {'schema', 'configuration', 'current_index',
                                                          'triggered_scenarios', 'blackboard'} or snapshot['schema'] != SCHEMA:
        raise ValueError('invalid triggerer snapshot')
    target_before = capture_triggerer(node, blackboard)
    if snapshot['configuration'] != target_before['configuration']:
        raise ValueError('target route or trigger registry differs')
    cursor = snapshot['current_index']
    names = [entry['name'] for entry in target_before['configuration']['registry']]
    values = snapshot['blackboard']
    triggered = snapshot['triggered_scenarios']
    if (type(cursor) is not int or not 0 <= cursor < target_before['configuration']['route_length'] or
            not isinstance(values, dict) or set(values) != set(names) or any(type(v) is not bool for v in values.values()) or
            not isinstance(triggered, list) or any(not isinstance(v, str) or v not in names for v in triggered) or
            len(triggered) != len(set(triggered))):
        raise ValueError('invalid triggerer state')
    try:
        for name in names:
            if blackboard.set(name, values[name]) is not True:
                raise RuntimeError('blackboard rejected {}'.format(name))
        node._current_index = cursor
        node._triggered_scenarios = list(triggered)
    except Exception as exc:
        rollback_errors = []
        for name in names:
            try:
                if blackboard.set(name, target_before['blackboard'][name]) is not True:
                    rollback_errors.append(name)
            except Exception:
                rollback_errors.append(name)
        node._current_index = target_before['current_index']
        node._triggered_scenarios = list(target_before['triggered_scenarios'])
        if rollback_errors:
            raise RuntimeError('triggerer restore failed; blackboard rollback failed for {}'.format(
                ', '.join(rollback_errors))) from exc
        raise
