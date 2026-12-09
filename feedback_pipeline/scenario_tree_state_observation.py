"""Read selected controlled-node state without claiming a restorable checkpoint.

The caller must retain frame bounds and acknowledge that the tree and its
blackboard are not locked against the scenario worker.
"""

_CAPTURE_TYPES = {
    'srunner.scenariomanager.scenarioatomics.atomic_behaviors.ScenarioTriggerer': 'triggerer',
    'srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions.DriveDistance': 'distance',
    'srunner.scenariomanager.scenarioatomics.atomic_behaviors.ScenarioTimeout': 'timeout',
    'srunner.scenarios.background_activity.BackgroundBehavior': 'background',
}


def observe_node_state(node, node_type):
    """Return a bounded diagnostic result; never restore or modify the node."""
    kind = _CAPTURE_TYPES.get(node_type)
    if kind is None:
        return {'status': 'unsupported', 'reason': 'no controlled state observer for this node type'}
    board = None
    try:
        if kind == 'background':
            from .background_inventory_observation import observe_background_fields
            state = observe_background_fields(node)
        elif kind == 'distance':
            from .drive_distance_checkpoint import capture_drive_distance
            state = capture_drive_distance(node)
        else:
            import py_trees
            board = py_trees.blackboard.Blackboard()
            if kind == 'triggerer':
                from .running_scenario_triggerer import capture_running_triggerer
                state = capture_running_triggerer(node, board)
            else:
                from .scenario_timeout_checkpoint import capture_scenario_timeout
                state = capture_scenario_timeout(node, board)
        # Fail at the node, rather than losing the entire rolling sample, if an
        # observer ever returns an object that cannot be persisted as strict JSON.
        import json
        json.dumps(state, allow_nan=False)
        return {'status': 'partial' if kind == 'background' else 'observed', 'state': state}
    except Exception as exc:
        result = {'status': 'error', 'reason': '{}: {}'.format(type(exc).__name__, str(exc)[:300])}
        if kind == 'timeout' and board is not None:
            # The benchmark criterion consumes the switch by setting it to None.
            # Keep absence, None, booleans and unexpected types distinguishable.
            try:
                key = 'AC_SwitchActorBlockedTest'
                value = board.__dict__.get(key)
                result['blocked_test_switch'] = {'present': key in board.__dict__,
                    'value': value if value is None or type(value) is bool else None,
                    'value_type': type(value).__name__}
            except Exception as diagnostic_exc:
                result['blocked_test_switch_error'] = '{}: {}'.format(
                    type(diagnostic_exc).__name__, str(diagnostic_exc)[:300])
        return result


def observe_blocked_timeout_pair(nodes):
    """Observe the unique running pair, or report why no pair can be selected."""
    timeout_type = 'srunner.scenariomanager.scenarioatomics.atomic_behaviors.ScenarioTimeout'
    blocked_type = 'srunner.scenariomanager.scenarioatomics.atomic_criteria.ActorBlockedTest'
    timeouts = [(path, node) for path, node, kind, status in nodes if kind == timeout_type and status == 'RUNNING']
    blocked = [(path, node) for path, node, kind, status in nodes if kind == blocked_type and status == 'RUNNING']
    if len(timeouts) != 1 or len(blocked) != 1:
        return {'status': 'unsupported', 'reason': 'requires exactly one running timeout and blocked test',
                'running_timeouts': len(timeouts), 'running_blocked_tests': len(blocked)}
    result = {'timeout_path': timeouts[0][0], 'blocked_test_path': blocked[0][0]}
    try:
        import json
        import py_trees
        from .blocked_timeout_checkpoint import capture_blocked_timeout
        state = capture_blocked_timeout(timeouts[0][1], blocked[0][1], py_trees.blackboard.Blackboard())
        json.dumps(state, allow_nan=False)
        result.update(status='observed', state=state)
    except Exception as exc:
        result.update(status='error', reason='{}: {}'.format(type(exc).__name__, str(exc)[:300]))
    return result
