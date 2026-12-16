"""Controlled snapshot of a consumed ScenarioTimeout/ActorBlockedTest switch.

This component experiment assumes exclusive ownership of the tree and board;
it is not a benchmark checkpoint or a substitute for provider/actor state.
"""
import hashlib
import inspect
import math

from .scenario_timeout_checkpoint import capture_scenario_timeout, restore_scenario_timeout, _board_value

SCHEMA = 'feedback-blocked-timeout-controlled-v1'
HASHES = {'update': 'cb6f002f65c8286c0f568df4cead880aa7689ca773e250447f2d22414a53d852',
          'initialise': '9a80cb41b1db2118e405d61a0e705813ea0c68a3877f0c7944eb32ac31bde03d',
          'terminate': 'e8b5155007d7f896570d3807e8da9f214f94e9f3b6e7cb5f3759e424d8b8c7c3',
          'tick': '4d615c7a007ea26b7e40efae4e537ce7ce0424f55f8bc4c313badb711b5bbcc4',
          'clock': '84c24fe466f943f4be04028ff184e59fe402f0e8b05a86f20a56b8625d691bbe'}


def _number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError('{} must be finite'.format(name))
    return float(value)


def _check_node(node, expected_status):
    import py_trees
    from srunner.scenariomanager.scenarioatomics.atomic_criteria import ActorBlockedTest, Criterion
    from srunner.scenariomanager.timer import GameTime
    if type(node) is not ActorBlockedTest or node.status != expected_status:
        raise ValueError('unsupported ActorBlockedTest type or lifecycle')
    methods = {'update': ActorBlockedTest.update, 'initialise': Criterion.initialise,
               'terminate': Criterion.terminate, 'tick': py_trees.behaviour.Behaviour.tick,
               'clock': GameTime.on_carla_tick}
    try:
        hashes = {key: hashlib.sha256(inspect.getsource(method).encode()).hexdigest()
                  for key, method in methods.items()}
    except (OSError, TypeError) as exc:
        raise ValueError('ActorBlockedTest source unavailable') from exc
    if hashes != HASHES:
        raise ValueError('unsupported ActorBlockedTest implementation')
    if not GameTime._init:
        raise ValueError('game clock is not initialized')
    min_speed = _number(node._min_speed, 'minimum speed')
    max_time = _number(node._max_time, 'maximum time')
    if min_speed < 0 or max_time <= 0 or type(node.optional) is not bool or type(node._terminate_on_failure) is not bool:
        raise ValueError('unsupported ActorBlockedTest configuration')
    if node.events or node.test_status != 'INIT' or node.actual_value != 0 or node.success_value != 0:
        raise ValueError('ActorBlockedTest must have no prior events or result')
    if type(node._active) is not bool:
        raise ValueError('invalid blocked-test active flag')
    return {'min_speed': min_speed, 'max_time': max_time, 'optional': node.optional,
            'terminate_on_failure': node._terminate_on_failure}


def _observe_timer(previous, now):
    if previous is None:
        return {'kind': 'none'}
    previous = _number(previous, 'last valid time')
    if previous == 0:
        return {'kind': 'zero'}  # The benchmark tests this value for truthiness.
    if previous < 0 or previous > now:
        raise ValueError('invalid blocked-test last valid time')
    return {'kind': 'elapsed', 'seconds': now - previous}


def observe_running_blocked_test(blocked, board):
    """Observe one running criterion without asserting timeout or actor restoration."""
    import py_trees
    from srunner.scenariomanager.timer import GameTime
    if type(board) is not py_trees.blackboard.Blackboard:
        raise ValueError('unsupported blackboard type')
    config = _check_node(blocked, py_trees.common.Status.RUNNING)
    actor_id = getattr(blocked.actor, 'id', None)
    if type(actor_id) is not int or actor_id < 0:
        raise ValueError('invalid blocked-test actor id')
    now = _number(GameTime.get_time(), 'game time')
    return {'configuration': config, 'active': blocked._active, 'actor_id': actor_id,
            'last_valid_time': _observe_timer(blocked._time_last_valid_state, now),
            'blocked_test_switch': _board_value(board, 'AC_SwitchActorBlockedTest')}


def capture_blocked_timeout(timeout, blocked, board):
    import py_trees
    from srunner.scenariomanager.timer import GameTime
    config = _check_node(blocked, py_trees.common.Status.RUNNING)
    timeout_state = capture_scenario_timeout(timeout, board, allow_consumed_switch=True)
    if timeout_state['blackboard']['AC_SwitchActorBlockedTest'] != {'present': True, 'value': None}:
        raise ValueError('blocked-test switch must have been consumed')
    now = _number(GameTime.get_time(), 'game time')
    timer = _observe_timer(blocked._time_last_valid_state, now)
    return {'schema': SCHEMA, 'timeout': timeout_state, 'blocked': {
        'configuration': config, 'active': blocked._active, 'last_valid_time': timer}}


def restore_blocked_timeout(timeout, blocked, board, snapshot):
    import py_trees
    from srunner.scenariomanager.timer import GameTime
    config = _check_node(blocked, py_trees.common.Status.INVALID)
    if blocked._active is not True or blocked._time_last_valid_state is not None:
        raise ValueError('target blocked test must be fresh')
    if not isinstance(snapshot, dict) or set(snapshot) != {'schema', 'timeout', 'blocked'} or snapshot['schema'] != SCHEMA:
        raise ValueError('invalid coupled snapshot')
    state = snapshot['blocked']
    if not isinstance(state, dict) or set(state) != {'configuration', 'active', 'last_valid_time'} or \
            state['configuration'] != config or type(state['active']) is not bool:
        raise ValueError('incompatible blocked-test state')
    timer = state['last_valid_time']
    if not isinstance(timer, dict):
        raise ValueError('invalid blocked-test timer')
    if timer == {'kind': 'none'}:
        previous = None
    elif timer == {'kind': 'zero'}:
        previous = 0.0
    elif set(timer) == {'kind', 'seconds'} and timer['kind'] == 'elapsed':
        elapsed = _number(timer['seconds'], 'elapsed blocked-test time')
        previous = _number(GameTime.get_time(), 'target game time') - elapsed
        if elapsed < 0 or previous <= 0:
            raise ValueError('target clock cannot preserve blocked-test timer truthiness')
    else:
        raise ValueError('invalid blocked-test timer')
    timeout_state = snapshot['timeout']
    if not isinstance(timeout_state, dict) or timeout_state.get('blackboard', {}).get('AC_SwitchActorBlockedTest') != {'present': True, 'value': None}:
        raise ValueError('coupled snapshot requires consumed switch')
    # All blocked-test validation precedes timeout mutation. Timeout restore
    # validates its snapshot and target before modifying the shared board.
    restore_scenario_timeout(timeout, board, timeout_state, allow_consumed_switch=True)
    blocked._active = state['active']
    blocked._time_last_valid_state = previous
    blocked.status = py_trees.common.Status.RUNNING
