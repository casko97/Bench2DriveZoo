"""Controlled snapshot of a running local ScenarioRunner DriveDistance node."""
import hashlib
import inspect
import math

SCHEMA = 'feedback-drive-distance-controlled-v1'
SUPPORTED_TYPE = 'srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions.DriveDistance'
HASHES = {'initialise': '6b3215ea1708d31f627ce13275b4ce75a0d14e4c881b38d63c9e804f2ce3a19d',
          'update': '18d348284f779cdec06550e2ab3e762d4ebd43e2d276dd036e011c423892a827',
          'calculate_distance': 'ee1224476d4e564ea6e0f366e25d62ab4b05db64fd78ebef5a25a75b942c4e7d',
          'tick': '4d615c7a007ea26b7e40efae4e537ce7ce0424f55f8bc4c313badb711b5bbcc4'}


def _check_supported(node):
    import py_trees
    from srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions import calculate_distance
    cls = type(node)
    if '{}.{}'.format(cls.__module__, cls.__qualname__) != SUPPORTED_TYPE:
        raise ValueError('unsupported DriveDistance type')
    methods = {'initialise': cls.initialise, 'update': cls.update,
               'calculate_distance': calculate_distance, 'tick': py_trees.behaviour.Behaviour.tick}
    try:
        hashes = {name: hashlib.sha256(inspect.getsource(method).encode('utf-8')).hexdigest()
                  for name, method in methods.items()}
    except (OSError, TypeError) as exc:
        raise ValueError('DriveDistance source unavailable') from exc
    if hashes != HASHES:
        raise ValueError('unsupported DriveDistance or behavior implementation')


def _number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError('{} must be finite'.format(name))
    return float(value)


def _location(location):
    if location is None:
        raise ValueError('DriveDistance has no previous location')
    return [_number(getattr(location, key), key) for key in ('x', 'y', 'z')]


def capture_drive_distance(node):
    """Capture a running node only; caller owns tick ordering and actor mapping."""
    import py_trees
    _check_supported(node)
    if node.status != py_trees.common.Status.RUNNING:
        raise ValueError('DriveDistance must be running')
    target = _number(node._target_distance, 'target distance')
    distance = _number(node._distance, 'accumulated distance')
    if target <= 0 or distance < 0 or distance > target:
        raise ValueError('invalid running DriveDistance values')
    return {'schema': SCHEMA, 'target_distance': target, 'accumulated_distance': distance,
            'previous_location': _location(node._location)}


def restore_drive_distance(node, snapshot, location_factory):
    """Restore a fresh target node in an isolated single-threaded experiment."""
    import py_trees
    _check_supported(node)
    if (node.status != py_trees.common.Status.INVALID or node._location is not None or node._distance != 0):
        raise ValueError('target DriveDistance must be fresh and invalid')
    if not isinstance(snapshot, dict) or set(snapshot) != {'schema', 'target_distance',
                                                           'accumulated_distance', 'previous_location'} or snapshot['schema'] != SCHEMA:
        raise ValueError('invalid DriveDistance snapshot')
    target = _number(snapshot['target_distance'], 'target distance')
    distance = _number(snapshot['accumulated_distance'], 'accumulated distance')
    coordinates = snapshot['previous_location']
    if (target <= 0 or target != _number(node._target_distance, 'target distance') or distance < 0 or distance > target or
            not isinstance(coordinates, list) or len(coordinates) != 3):
        raise ValueError('incompatible DriveDistance snapshot')
    x, y, z = (_number(value, 'location') for value in coordinates)
    location = location_factory(x=x, y=y, z=z)
    if _location(location) != [x, y, z]:
        raise ValueError('location factory did not preserve coordinates')
    node._distance = distance
    node._location = location
    # py_trees re-initialises nodes unless their previous status is RUNNING.
    node.status = py_trees.common.Status.RUNNING
