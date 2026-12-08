"""Guard one controlled two-child py_trees parallel; not a general tree snapshot."""
import hashlib
import inspect

SCHEMA = 'feedback-distance-timeout-parallel-v1'
TICK_SHA256 = 'c624729850989d87d37a569bd4691cd27429279fdfedee1e4607583fed1b2015'
INIT_SHA256 = '428684c2eaaf11db9a7abdd30d12060462c286f7a3c81d5556518f36d8a9162c'
CHILDREN = ('srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions.DriveDistance',
            'srunner.scenariomanager.scenarioatomics.atomic_behaviors.ScenarioTimeout')


def _validate(tree):
    import py_trees
    if type(tree) is not py_trees.composites.Parallel or tree.policy != py_trees.common.ParallelPolicy.SUCCESS_ON_ONE:
        raise ValueError('unsupported controlled parallel')
    try:
        tick = hashlib.sha256(inspect.getsource(type(tree).tick).encode()).hexdigest()
        init = hashlib.sha256(inspect.getsource(type(tree).initialise).encode()).hexdigest()
    except (OSError, TypeError) as exc:
        raise ValueError('parallel source unavailable') from exc
    if tick != TICK_SHA256 or init != INIT_SHA256:
        raise ValueError('unsupported parallel implementation')
    types = tuple('{}.{}'.format(type(node).__module__, type(node).__qualname__) for node in tree.children)
    if types != CHILDREN or any(node.status != py_trees.common.Status.RUNNING for node in tree.children):
        raise ValueError('controlled parallel children must be the two running behaviors')


def capture_running_parallel(tree):
    import py_trees
    _validate(tree)
    if tree.status != py_trees.common.Status.RUNNING:
        raise ValueError('source parallel must be running')
    return {'schema': SCHEMA, 'policy': 'SUCCESS_ON_ONE', 'child_types': list(CHILDREN)}


def restore_running_parallel(tree, snapshot):
    import py_trees
    _validate(tree)
    if tree.status != py_trees.common.Status.INVALID:
        raise ValueError('target parallel must be fresh')
    if snapshot != {'schema': SCHEMA, 'policy': 'SUCCESS_ON_ONE', 'child_types': list(CHILDREN)}:
        raise ValueError('incompatible controlled parallel snapshot')
    tree.status = py_trees.common.Status.RUNNING
