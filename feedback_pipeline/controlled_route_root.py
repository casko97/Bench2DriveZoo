"""One controlled route root with a triggerer, scenario and criteria subtree."""
import hashlib
import inspect
import math
from types import SimpleNamespace

from .controlled_scenario_sequence import capture_scenario_sequence
from .running_scenario_triggerer import capture_running_triggerer
from .scenario_timeout_criterion import capture_timeout_criterion

SCHEMA = 'feedback-controlled-route-root-v1'
HASHES = {'criterion_builder': 'cbf1589de3cfe57e3cb41f6d1fd22cd9d0ff49fca72d562497922b782483882f',
          'idle_constructor': 'c1bdf29fa30ebde533394094f3d02cc7187cf0370df2c3d0b04e2de3222a4010',
          'idle_initialise': '92691917c14dbffd07115df2ef2a4fe2d71545a4024a49fa2891e36b96b606cb',
          'idle_update': '020add9c937af8b6bcbb2ba8a9a0a60c0bdf505dc2bf30bdde2f7905e248202b',
          'parallel_tick': 'c624729850989d87d37a569bd4691cd27429279fdfedee1e4607583fed1b2015',
          'sequence_tick': 'ade0b4269b397ea7c78fd4d0a84f0e33dfcd81855110ad6c69d149e104cb41d7'}


def _check_sources():
    import py_trees
    from leaderboard.scenarios.route_scenario import RouteScenario
    from srunner.scenariomanager.scenarioatomics.atomic_behaviors import Idle
    methods = {'criterion_builder': RouteScenario._create_criterion_tree, 'idle_update': Idle.update,
               'idle_constructor': Idle.__init__, 'idle_initialise': Idle.initialise,
               'parallel_tick': py_trees.composites.Parallel.tick, 'sequence_tick': py_trees.composites.Sequence.tick}
    try:
        hashes = {name: hashlib.sha256(inspect.getsource(method).encode()).hexdigest()
                  for name, method in methods.items()}
    except (OSError, TypeError) as exc:
        raise ValueError('route root source unavailable') from exc
    if hashes != HASHES:
        raise ValueError('unsupported route root implementation')


def build_controlled_route_root(triggerer, scenario_sequence, criterion, route_variable, background=None):
    import py_trees
    from leaderboard.scenarios.route_scenario import RouteScenario
    if not isinstance(route_variable, str) or not route_variable:
        raise ValueError('route variable must be nonempty')
    _check_sources()
    behavior = py_trees.composites.Parallel('controlled route behavior', policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ALL)
    behavior.add_children([triggerer] + ([background] if background is not None else []) + [scenario_sequence])
    scenario = SimpleNamespace(name='controlled scenario', config=SimpleNamespace(route_var_name=route_variable))
    # This builder does not use self; avoid constructing or destroying a real RouteScenario.
    criteria = RouteScenario._create_criterion_tree(None, scenario, [criterion])
    root = py_trees.composites.Parallel('controlled route root', policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ONE)
    root.add_children([behavior, criteria])
    return root


def _validate(root, board, route_variable, *, source):
    import py_trees
    from srunner.scenariomanager.scenarioatomics.atomic_behaviors import Idle
    from srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions import WaitForBlackboardVariable
    _check_sources()
    if type(board) is not py_trees.blackboard.Blackboard or type(root) is not py_trees.composites.Parallel or len(root.children) != 2:
        raise ValueError('unsupported controlled route root')
    behavior, criteria = root.children
    expected = py_trees.common.Status.RUNNING if source else py_trees.common.Status.INVALID
    if (root.status != expected or root.policy != py_trees.common.ParallelPolicy.SUCCESS_ON_ONE or
            type(behavior) is not py_trees.composites.Parallel or behavior.status != expected or
            behavior.policy != py_trees.common.ParallelPolicy.SUCCESS_ON_ALL or len(behavior.children) not in (2, 3) or
            type(criteria) is not py_trees.composites.Sequence or criteria.status != expected or
            criteria.current_index != (1 if source else -1) or len(criteria.children) != 3):
        raise ValueError('route root parents are not in the supported boundary state')
    start, criterion_tree, idle = criteria.children
    if (type(start) is not WaitForBlackboardVariable or start._variable_name != route_variable or
            start._variable_value is not True or start.status != (py_trees.common.Status.SUCCESS if source else expected) or
            type(idle) is not Idle or idle.status != py_trees.common.Status.INVALID or
            idle._duration != math.inf or idle._start_time != 0):
        raise ValueError('route criteria wrapper is not in the supported boundary state')
    triggerer, scenario = behavior.children[0], behavior.children[-1]
    background = None
    if len(behavior.children) == 3:
        from .controlled_background_road import ControlledBackgroundRoad, capture_background_lifecycle
        from .controlled_lifecycle_road import ControlledLifecycleRoad, capture_lifecycle_road
        node = behavior.children[1]
        if type(node) is ControlledBackgroundRoad:
            background = capture_background_lifecycle(node)
        elif type(node) is ControlledLifecycleRoad:
            background = capture_lifecycle_road(node)
        else:
            raise ValueError('unsupported controlled background road adapter')
    capture_running_triggerer(triggerer, board)
    capture_scenario_sequence(scenario, board, route_variable)
    capture_timeout_criterion(criterion_tree, board, route_variable)
    return behavior, criteria, start, background


def capture_controlled_route_root(root, board, route_variable):
    _, _, _, background = _validate(root, board, route_variable, source=True)
    result = {'schema': SCHEMA, 'route_variable': route_variable, 'criteria_index': 1}
    if background is not None:
        result['background'] = background
    return result


def restore_controlled_route_root(root, board, snapshot):
    import py_trees
    if (not isinstance(snapshot, dict) or set(snapshot) not in ({'schema', 'route_variable', 'criteria_index'},
                                                                {'schema', 'route_variable', 'criteria_index', 'background'}) or
            snapshot['schema'] != SCHEMA or type(snapshot['criteria_index']) is not int or snapshot['criteria_index'] != 1 or
            not isinstance(snapshot['route_variable'], str) or not snapshot['route_variable']):
        raise ValueError('invalid route root snapshot')
    behavior, criteria, start, background = _validate(root, board, snapshot['route_variable'], source=False)
    if snapshot.get('background') != background:
        raise ValueError('incompatible controlled background road adapter')
    start.status = py_trees.common.Status.SUCCESS
    criteria.current_index = 1
    criteria.status = behavior.status = root.status = py_trees.common.Status.RUNNING
