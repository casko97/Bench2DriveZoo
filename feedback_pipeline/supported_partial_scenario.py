"""Preflight the scenario tree supported by the current partial reconstruction."""


def require_inactive_t_junction(bundle):
    inventory = bundle.get('preflight', {}).get('scenario_tree_inventory', {})
    nodes = inventory.get('nodes', [])
    if not isinstance(nodes, list):
        raise ValueError('scenario inventory nodes are unavailable')
    by_path = {}
    for node in nodes:
        path = node.get('path')
        if not isinstance(path, list) or any(type(index) is not int or index < 0 for index in path):
            raise ValueError('scenario inventory contains invalid paths')
        key = tuple(path)
        if key in by_path:
            raise ValueError('scenario inventory contains duplicate paths')
        by_path[key] = node
    direct = sorted(path for path in by_path if len(path) == 3 and path[:2] == (2, 0))
    if direct != [(2, 0, 0), (2, 0, 1), (2, 0, 2)]:
        raise ValueError('partial reconstruction supports one T-junction scenario only')
    expected = {
        (2, 0, 0): ('ScenarioTriggerer', 'RUNNING'),
        (2, 0, 1): ('BackgroundBehavior', 'RUNNING'),
        (2, 0, 2): ('Sequence', 'RUNNING'),
        (2, 0, 2, 0): ('WaitForBlackboardVariable', 'RUNNING'),
        (2, 0, 2, 1): ('Sequence', 'INVALID'),
        (2, 0, 2, 1, 0, 0): ('DriveDistance', 'INVALID'),
        (2, 0, 2, 1, 0, 1): ('ScenarioTimeout', 'INVALID'),
        (3, 8): ('Sequence', 'RUNNING'),
        (3, 8, 0): ('WaitForBlackboardVariable', 'RUNNING'),
        (3, 8, 1): ('Parallel', 'INVALID'),
        (3, 8, 1, 0): ('ScenarioTimeoutTest', 'INVALID'),
    }
    for path, (kind, status) in expected.items():
        node = by_path.get(path, {})
        if node.get('type', '').split('.')[-1] != kind or node.get('status') != status:
            raise ValueError('partial reconstruction requires the supported inactive T-junction state at {}'.format(path))
    if by_path[(2, 0, 2)].get('name') != 'T_Junction' or by_path[(3, 8)].get('name') != 'T_Junction':
        raise ValueError('partial reconstruction supports T-junction scenarios only')
    return {'scenario': 'T_Junction', 'state': 'inactive', 'training_ready': False,
            'scope': 'observed tree shape only; not full scenario-state validation'}
