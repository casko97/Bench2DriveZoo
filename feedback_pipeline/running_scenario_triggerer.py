"""Controlled running ScenarioTriggerer lifecycle, excluding waypoint-follower state."""
import hashlib
import inspect

from .scenario_triggerer_checkpoint import capture_triggerer, restore_triggerer

SCHEMA = 'feedback-running-triggerer-controlled-v1'
INITIALISE_SHA256 = 'b9a4588503e112f50e625b39ba188a8e4e45b57c6c025a4b2455b619a7e309de'
TICK_SHA256 = '4d615c7a007ea26b7e40efae4e537ce7ce0424f55f8bc4c313badb711b5bbcc4'


def validate_triggerer_environment(node, board):
    import py_trees
    from srunner.scenariomanager.scenarioatomics.atomic_behaviors import ScenarioTriggerer
    if type(node) is not ScenarioTriggerer or type(board) is not py_trees.blackboard.Blackboard:
        raise ValueError('unsupported triggerer or blackboard type')
    try:
        init_hash = hashlib.sha256(inspect.getsource(ScenarioTriggerer.initialise).encode()).hexdigest()
        tick_hash = hashlib.sha256(inspect.getsource(py_trees.behaviour.Behaviour.tick).encode()).hexdigest()
    except (OSError, TypeError) as exc:
        raise ValueError('triggerer lifecycle source unavailable') from exc
    if init_hash != INITIALISE_SHA256 or tick_hash != TICK_SHA256:
        raise ValueError('unsupported triggerer lifecycle implementation')
    actor_id = getattr(node._actor, 'id', None)
    if type(actor_id) is not int or actor_id < 0:
        raise ValueError('triggerer actor must have a valid ID')
    keys = ('running_WF_actor_{}'.format(actor_id), 'terminate_WF_actor_{}'.format(actor_id))
    if any(key in board.__dict__ for key in keys):
        raise ValueError('waypoint-follower blackboard state is outside this controlled experiment')


def capture_running_triggerer(node, board):
    import py_trees
    validate_triggerer_environment(node, board)
    if node.status != py_trees.common.Status.RUNNING:
        raise ValueError('triggerer must be running')
    return {'schema': SCHEMA, 'triggerer': capture_triggerer(node, board)}


def restore_running_triggerer(node, board, snapshot):
    import py_trees
    validate_triggerer_environment(node, board)
    if node.status != py_trees.common.Status.INVALID:
        raise ValueError('target triggerer must be fresh')
    if not isinstance(snapshot, dict) or set(snapshot) != {'schema', 'triggerer'} or snapshot['schema'] != SCHEMA:
        raise ValueError('invalid running triggerer snapshot')
    restore_triggerer(node, board, snapshot['triggerer'])
    node.status = py_trees.common.Status.RUNNING
