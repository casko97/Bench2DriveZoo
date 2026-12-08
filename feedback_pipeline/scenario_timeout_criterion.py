"""Controlled snapshot of a running, event-free timeout criterion subtree."""
import hashlib
import inspect

SCHEMA = 'feedback-timeout-criterion-parallel-v1'
HASHES = {'criterion_update': '94f3145f6b033fd7fa78e9f311b02c6982511e393b9ecea92cee0640df1ce18f',
          'criterion_terminate': '18b070287ed09a3c68a2de22dd0a1eda5907b2b7e20a1c73210a0e9514ffe30c',
          'base_initialise': '9a80cb41b1db2118e405d61a0e705813ea0c68a3877f0c7944eb32ac31bde03d',
          'base_terminate': 'e8b5155007d7f896570d3807e8da9f214f94e9f3b6e7cb5f3759e424d8b8c7c3',
          'wait_update': '508223bcf0dc015911362d1ff4343e667de6e8b4f5cfbab8eeaa94f740cf3583',
          'game_frame': 'b2a9a30e6b78ea7302d493d5c90b4efa156fcb5299490cec5cccc5690fe65ba2',
          'parallel_tick': 'c624729850989d87d37a569bd4691cd27429279fdfedee1e4607583fed1b2015'}


def _validate(tree, board, route_variable, expected_status):
    import py_trees
    from srunner.scenariomanager.scenarioatomics.atomic_criteria import Criterion, ScenarioTimeoutTest
    from srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions import WaitForBlackboardVariable
    from srunner.scenariomanager.timer import GameTime
    if (type(board) is not py_trees.blackboard.Blackboard or type(tree) is not py_trees.composites.Parallel or
            tree.policy != py_trees.common.ParallelPolicy.SUCCESS_ON_ONE or len(tree.children) != 2 or
            not isinstance(route_variable, str) or not route_variable or tree.status != expected_status):
        raise ValueError('unsupported timeout criterion parallel')
    criterion, waiter = tree.children
    if type(criterion) is not ScenarioTimeoutTest or type(waiter) is not WaitForBlackboardVariable:
        raise ValueError('unsupported timeout criterion children')
    methods = {'criterion_update': ScenarioTimeoutTest.update, 'criterion_terminate': ScenarioTimeoutTest.terminate,
               'base_initialise': Criterion.initialise, 'base_terminate': Criterion.terminate,
               'wait_update': WaitForBlackboardVariable.update, 'game_frame': GameTime.get_frame,
               'parallel_tick': py_trees.composites.Parallel.tick}
    try:
        hashes = {name: hashlib.sha256(inspect.getsource(method).encode()).hexdigest()
                  for name, method in methods.items()}
    except (OSError, TypeError) as exc:
        raise ValueError('timeout criterion source unavailable') from exc
    if hashes != HASHES:
        raise ValueError('unsupported timeout criterion implementation')
    if (criterion.status != expected_status or waiter.status != expected_status or criterion.events or
            criterion.actual_value != 0 or criterion.test_status != 'INIT' or criterion.success_value != 0 or
            criterion._terminate_on_failure is not False or type(criterion.optional) is not bool or
            not isinstance(criterion._scenario_name, str) or not criterion._scenario_name or
            waiter._variable_name != route_variable or waiter._variable_value is not False):
        raise ValueError('timeout criterion subtree is not in its supported initial state')
    return criterion, waiter


def capture_timeout_criterion(tree, board, route_variable):
    import py_trees
    criterion, _ = _validate(tree, board, route_variable, py_trees.common.Status.RUNNING)
    if board.get(route_variable) is not True:
        raise ValueError('controlled scenario route flag must be True')
    return {'schema': SCHEMA, 'scenario_name': criterion._scenario_name, 'optional': criterion.optional,
            'route_variable': route_variable, 'route_flag': True}


def restore_timeout_criterion(tree, board, snapshot):
    import py_trees
    if not isinstance(snapshot, dict) or set(snapshot) != {'schema', 'scenario_name', 'optional',
                                                          'route_variable', 'route_flag'} or snapshot['schema'] != SCHEMA:
        raise ValueError('invalid timeout criterion snapshot')
    route_variable = snapshot['route_variable']
    criterion, waiter = _validate(tree, board, route_variable, py_trees.common.Status.INVALID)
    if (snapshot['route_flag'] is not True or type(snapshot['optional']) is not bool or
            snapshot['optional'] != criterion.optional or snapshot['scenario_name'] != criterion._scenario_name):
        raise ValueError('incompatible timeout criterion snapshot')
    board.set(route_variable, True, overwrite=True)
    criterion.status = waiter.status = tree.status = py_trees.common.Status.RUNNING
