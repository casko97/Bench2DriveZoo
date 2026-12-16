"""Build the inactive T-junction subtree and restore its blocked-test peer.

This is a constrained diagnostic, not a general ScenarioRunner snapshot.
"""
import hashlib
from pathlib import Path
from types import SimpleNamespace

from .benchmark_pdm_context import T_JUNCTION_SOURCE_SHA256


def build_inactive_t_junction(ego, registry, context, blocked_state):
    import py_trees
    from srunner.scenarios import t_junction
    from srunner.scenarios.basic_scenario import BasicScenario
    from srunner.scenarios.route_scenario import RouteScenario
    from srunner.scenariomanager.scenarioatomics.atomic_criteria import ActorBlockedTest
    from srunner.scenariomanager.timer import GameTime
    from .blocked_timeout_checkpoint import _check_node, observe_running_blocked_test

    if (hashlib.sha256(Path(t_junction.__file__).read_bytes()).hexdigest() != T_JUNCTION_SOURCE_SHA256 or
            not context.get('empty_garage_context_candidate') or len(context.get('initialized', [])) != 1 or
            len(registry) != 1 or not GameTime._init):
        raise ValueError('unsupported T-junction scenario or clock')
    entry = context['initialized'][0]
    if entry.get('class') != 'T_Junction' or entry.get('actor_ids') or not isinstance(entry.get('name'), str):
        raise ValueError('unsupported initialized T-junction')
    name, location = registry[0]
    board = py_trees.blackboard.Blackboard()
    if board.get(name) is not False:
        raise ValueError('scenario must be inactive at the candidate')
    config = SimpleNamespace(name=entry['name'], route_var_name=name,
                             trigger_points=[SimpleNamespace(location=location)])
    scenario = SimpleNamespace(name='T_Junction', ego_vehicles=[ego], config=config,
                               route_mode=True, _scenario_timeout=240)
    behavior = py_trees.composites.Sequence()
    behavior.add_child(BasicScenario._setup_scenario_trigger(scenario, config))
    native_behavior = t_junction.T_Junction._create_behavior(scenario)
    behavior.add_child(native_behavior)
    behavior.name = native_behavior.name
    behavior.add_child(BasicScenario._setup_scenario_end(scenario, config))
    criteria = t_junction.T_Junction._create_test_criteria(scenario)
    criterion_tree = RouteScenario._create_criterion_tree(None, scenario, criteria)
    configuration = blocked_state['configuration']
    blocked = ActorBlockedTest(ego, configuration['min_speed'], configuration['max_time'],
                               name='AgentBlockedTest', optional=configuration['optional'],
                               terminate_on_failure=configuration['terminate_on_failure'])
    if _check_node(blocked, py_trees.common.Status.INVALID) != configuration:
        raise ValueError('blocked-test configuration differs')
    switch = blocked_state['blocked_test_switch']
    if switch != {'present': False, 'value': None} or type(blocked_state['active']) is not bool:
        raise ValueError('unsupported blocked-test switch or state')
    timer = blocked_state['last_valid_time']
    if timer.get('kind') != 'elapsed' or not isinstance(timer.get('seconds'), (int, float)):
        raise ValueError('unsupported blocked-test timer')
    previous = GameTime.get_time() - timer['seconds']
    if previous <= 0 or timer['seconds'] < 0:
        raise ValueError('cannot restore blocked-test timer')
    blocked._active, blocked._time_last_valid_state = blocked_state['active'], previous
    blocked.status = py_trees.common.Status.RUNNING
    observation = observe_running_blocked_test(blocked, board)
    if (any(observation[k] != blocked_state[k] for k in ('configuration', 'active', 'blocked_test_switch')) or
            observation['last_valid_time']['kind'] != 'elapsed' or
            abs(observation['last_valid_time']['seconds'] - timer['seconds']) > 1e-6):
        raise ValueError('blocked-test observation differs')
    behavior.tick_once()
    criterion_tree.tick_once()
    if behavior.status != py_trees.common.Status.RUNNING or criterion_tree.status != py_trees.common.Status.RUNNING:
        raise ValueError('inactive scenario wrapper did not enter running state')
    return behavior, criterion_tree, blocked
