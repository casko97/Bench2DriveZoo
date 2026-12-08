"""One controlled BasicScenario trigger/behavior/end sequence, not a general tree snapshot."""
import hashlib
import inspect
from types import SimpleNamespace

SCHEMA = 'feedback-scenario-sequence-controlled-v1'
HASHES = {'trigger': 'caa9bb1cb76b812c819727d6bd8ba4b28d95dfc43f6f9ad8b36922f38aa3a486',
          'end': 'e8506b9dea09f1f462e14cb02afd54752c9bc9e4d9c3a413bde08df4629b155e',
          'sequence_tick': 'ade0b4269b397ea7c78fd4d0a84f0e33dfcd81855110ad6c69d149e104cb41d7',
          'setter_init': 'dc1434859be48f5fff6261f4bbf789e1d506c782c117eb286396a444aee75c0c',
          'wait_forever': 'cedcf137995bb28a31255f633ef14cf34d3b5cf4e6b570eedd07b8d22d7659f3',
          'trigger_wait': '508223bcf0dc015911362d1ff4343e667de6e8b4f5cfbab8eeaa94f740cf3583',
          'trigger_init': '5b77bdcef453e37886406504b9735c86e5f9095bdfb78552045beceb6bc7b7b4'}


def _check_sources():
    import py_trees
    from srunner.scenarios.basic_scenario import BasicScenario
    from srunner.scenariomanager.scenarioatomics.atomic_behaviors import WaitForever
    from srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions import WaitForBlackboardVariable
    methods = {'trigger': BasicScenario._setup_scenario_trigger, 'end': BasicScenario._setup_scenario_end,
               'sequence_tick': py_trees.composites.Sequence.tick,
               'setter_init': py_trees.blackboard.SetBlackboardVariable.initialise,
               'wait_forever': WaitForever.update, 'trigger_wait': WaitForBlackboardVariable.update,
               'trigger_init': WaitForBlackboardVariable.__init__}
    try:
        hashes = {name: hashlib.sha256(inspect.getsource(method).encode()).hexdigest()
                  for name, method in methods.items()}
    except (OSError, TypeError) as exc:
        raise ValueError('scenario sequence source unavailable') from exc
    if hashes != HASHES:
        raise ValueError('unsupported scenario sequence implementation')


def build_scenario_sequence(parallel, route_variable):
    """Use BasicScenario's real trigger and end builders around a controlled behavior."""
    import py_trees
    from srunner.scenarios.basic_scenario import BasicScenario
    if type(parallel) is not py_trees.composites.Parallel or not isinstance(route_variable, str) or not route_variable:
        raise ValueError('invalid controlled scenario sequence inputs')
    _check_sources()
    scenario = object.__new__(BasicScenario)
    scenario.route_mode = True
    # The route-mode trigger still requires a truthy trigger-point object,
    # although it uses the blackboard name rather than the location.
    config = SimpleNamespace(route_var_name=route_variable, trigger_points=[SimpleNamespace(location=None)])
    start = scenario._setup_scenario_trigger(config)
    end = scenario._setup_scenario_end(config)
    tree = py_trees.composites.Sequence('controlled scenario behavior')
    tree.add_children([start, parallel, end])
    return tree


def _validate(tree, route_variable, *, source):
    import py_trees
    from srunner.scenariomanager.scenarioatomics.atomic_behaviors import WaitForever
    from srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions import WaitForBlackboardVariable
    _check_sources()
    if type(tree) is not py_trees.composites.Sequence or len(tree.children) != 3:
        raise ValueError('unsupported scenario sequence')
    start, parallel, end = tree.children
    expected_tree = py_trees.common.Status.RUNNING if source else py_trees.common.Status.INVALID
    expected_start = py_trees.common.Status.SUCCESS if source else py_trees.common.Status.INVALID
    if (tree.status != expected_tree or tree.current_index != (1 if source else -1) or
            type(start) is not WaitForBlackboardVariable or start.status != expected_start or
            start._variable_name != route_variable or start._variable_value is not True or
            type(parallel) is not py_trees.composites.Parallel or parallel.status != py_trees.common.Status.RUNNING or
            type(end) is not py_trees.composites.Sequence or end.status != py_trees.common.Status.INVALID or
            end.current_index != -1 or len(end.children) != 2):
        raise ValueError('scenario sequence is not in its supported boundary state')
    from .controlled_scenario_parallel import capture_running_parallel
    capture_running_parallel(parallel)
    setter, wait = end.children
    if (type(setter) is not py_trees.blackboard.SetBlackboardVariable or
            setter.variable_name != route_variable or setter.variable_value is not False or
            type(wait) is not WaitForever or setter.status != py_trees.common.Status.INVALID or
            wait.status != py_trees.common.Status.INVALID):
        raise ValueError('unsupported scenario end sequence')


def capture_scenario_sequence(tree, board, route_variable):
    import py_trees
    if type(board) is not py_trees.blackboard.Blackboard or not isinstance(route_variable, str) or not route_variable:
        raise ValueError('unsupported scenario sequence blackboard or route variable')
    _validate(tree, route_variable, source=True)
    if board.get(route_variable) is not True:
        raise ValueError('scenario route flag must be True at capture')
    return {'schema': SCHEMA, 'route_variable': route_variable, 'current_index': 1}


def restore_scenario_sequence(tree, board, snapshot):
    import py_trees
    if type(board) is not py_trees.blackboard.Blackboard:
        raise ValueError('unsupported scenario sequence blackboard')
    if (not isinstance(snapshot, dict) or set(snapshot) != {'schema', 'route_variable', 'current_index'} or
            snapshot['schema'] != SCHEMA or type(snapshot['current_index']) is not int or snapshot['current_index'] != 1 or
            not isinstance(snapshot['route_variable'], str) or not snapshot['route_variable']):
        raise ValueError('invalid scenario sequence snapshot')
    route_variable = snapshot['route_variable']
    _validate(tree, route_variable, source=False)
    if board.get(route_variable) is not True:
        raise ValueError('scenario route flag must be restored before sequence')
    tree.children[0].status = py_trees.common.Status.SUCCESS
    tree.current_index = 1
    tree.status = py_trees.common.Status.RUNNING
