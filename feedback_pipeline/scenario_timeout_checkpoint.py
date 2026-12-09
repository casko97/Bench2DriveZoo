"""Controlled snapshot of a running local ScenarioTimeout, relative to GameTime."""
import hashlib
import inspect
import math

SCHEMA = 'feedback-scenario-timeout-controlled-v1'
SUPPORTED_TYPE = 'srunner.scenariomanager.scenarioatomics.atomic_behaviors.ScenarioTimeout'
HASHES = {'initialise': 'e3bc79015c21b15ab5d15510e6140493f8c3d37caa5dd75bb3a3880f35c58209',
          'update': '3c25fa4c4afdb8138628a88e2fc1a213535c6d748b25a3510c543883ce1bea7f',
          'terminate': '705ca9741118b393a560392b6a7e7283fc8853746bffe99fb641e26a68ee583c',
          'clock_tick': '84c24fe466f943f4be04028ff184e59fe402f0e8b05a86f20a56b8625d691bbe',
          'tree_tick': '4d615c7a007ea26b7e40efae4e537ce7ce0424f55f8bc4c313badb711b5bbcc4'}


def _check_supported(node, board):
    import py_trees
    from srunner.scenariomanager.timer import GameTime
    cls = type(node)
    if '{}.{}'.format(cls.__module__, cls.__qualname__) != SUPPORTED_TYPE:
        raise ValueError('unsupported ScenarioTimeout type')
    if type(board) is not py_trees.blackboard.Blackboard:
        raise ValueError('unsupported blackboard type')
    methods = {'initialise': cls.initialise, 'update': cls.update, 'terminate': cls.terminate,
               'clock_tick': GameTime.on_carla_tick, 'tree_tick': py_trees.behaviour.Behaviour.tick}
    try:
        hashes = {name: hashlib.sha256(inspect.getsource(method).encode('utf-8')).hexdigest()
                  for name, method in methods.items()}
    except (OSError, TypeError) as exc:
        raise ValueError('ScenarioTimeout source unavailable') from exc
    if hashes != HASHES:
        raise ValueError('unsupported ScenarioTimeout or clock implementation')


def _number(value, name):
    if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value):
        raise ValueError('{} must be finite'.format(name))
    return float(value)


def _board_value(board, key):
    present = key in board.__dict__
    value = board.__dict__.get(key)
    if value is not None and type(value) is not bool:
        raise ValueError('timeout blackboard values must be Boolean or None')
    return {'present': present, 'value': value}


def capture_scenario_timeout(node, board, *, allow_consumed_switch=False):
    """Capture a running node at the caller's current GameTime boundary."""
    import py_trees
    from srunner.scenariomanager.timer import GameTime
    _check_supported(node, board)
    if not GameTime._init:
        raise ValueError('source GameTime is not initialized')
    if node.status != py_trees.common.Status.RUNNING or node._scenario_timeout is not False or node._terminated is not False:
        raise ValueError('ScenarioTimeout must be running and not terminated')
    duration = _number(node._duration, 'duration')
    now, start = _number(GameTime.get_time(), 'game time'), _number(node._start_time, 'start time')
    if duration <= 0 or now < start or not isinstance(node._scenario_name, str) or not node._scenario_name:
        raise ValueError('invalid running ScenarioTimeout values')
    switch = _board_value(board, 'AC_SwitchActorBlockedTest')
    if type(allow_consumed_switch) is not bool:
        raise ValueError('allow_consumed_switch must be Boolean')
    if not switch['present'] or (type(switch['value']) is not bool and
                                 not (allow_consumed_switch and switch['value'] is None)):
        raise ValueError('blocked-test switch must be a present Boolean')
    key = 'ScenarioTimeout_' + node._scenario_name
    return {'schema': SCHEMA, 'duration': duration, 'scenario_name': node._scenario_name,
            'elapsed_seconds': now - start, 'source_game_time': now,
            'blackboard': {'AC_SwitchActorBlockedTest': switch, key: _board_value(board, key)}}


def restore_scenario_timeout(node, board, snapshot, *, allow_consumed_switch=False):
    """Rebase elapsed time on the caller's already initialized target GameTime."""
    import py_trees
    from srunner.scenariomanager.timer import GameTime
    _check_supported(node, board)
    if not GameTime._init:
        raise ValueError('target GameTime is not initialized')
    if node.status != py_trees.common.Status.INVALID or node._scenario_timeout is not False or node._terminated is not False:
        raise ValueError('target ScenarioTimeout must be fresh and invalid')
    if not isinstance(snapshot, dict) or set(snapshot) != {'schema', 'duration', 'scenario_name',
            'elapsed_seconds', 'source_game_time', 'blackboard'} or snapshot['schema'] != SCHEMA:
        raise ValueError('invalid ScenarioTimeout snapshot')
    duration = _number(snapshot['duration'], 'duration')
    elapsed = _number(snapshot['elapsed_seconds'], 'elapsed time')
    _number(snapshot['source_game_time'], 'source game time')
    now = _number(GameTime.get_time(), 'target game time')
    name = snapshot['scenario_name']
    if (duration <= 0 or duration != _number(node._duration, 'target duration') or elapsed < 0 or
            not isinstance(name, str) or not name or name != node._scenario_name):
        raise ValueError('incompatible ScenarioTimeout snapshot')
    keys = ('AC_SwitchActorBlockedTest', 'ScenarioTimeout_' + name)
    values = snapshot['blackboard']
    if not isinstance(values, dict) or set(values) != set(keys):
        raise ValueError('invalid timeout blackboard snapshot')
    for key in keys:
        item = values[key]
        if (not isinstance(item, dict) or set(item) != {'present', 'value'} or type(item['present']) is not bool or
                (item['value'] is not None and type(item['value']) is not bool) or
                (not item['present'] and item['value'] is not None)):
            raise ValueError('invalid timeout blackboard value')
    if type(allow_consumed_switch) is not bool:
        raise ValueError('allow_consumed_switch must be Boolean')
    if not values[keys[0]]['present'] or (type(values[keys[0]]['value']) is not bool and
            not (allow_consumed_switch and values[keys[0]]['value'] is None)):
        raise ValueError('blocked-test switch must be a present Boolean')
    # This experiment owns the global blackboard; preserve absence as well as value.
    for key in keys:
        if values[key]['present']:
            board.set(key, values[key]['value'], overwrite=True)
        else:
            board.__dict__.pop(key, None)
    node._start_time = now - elapsed
    node.status = py_trees.common.Status.RUNNING
