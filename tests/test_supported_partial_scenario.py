import copy
import pytest
from feedback_pipeline.supported_partial_scenario import require_inactive_t_junction


def bundle():
    rows = [([2, 0, 0], 'ScenarioTriggerer', 'ScenarioTriggerer', 'RUNNING'),
            ([2, 0, 1], 'BackgroundActivity', 'BackgroundBehavior', 'RUNNING'),
            ([2, 0, 2], 'T_Junction', 'Sequence', 'RUNNING'),
            ([2, 0, 2, 0], 'Wait', 'WaitForBlackboardVariable', 'RUNNING'),
            ([2, 0, 2, 1], 'T_Junction', 'Sequence', 'INVALID'),
            ([2, 0, 2, 1, 0, 0], 'Distance', 'DriveDistance', 'INVALID'),
            ([2, 0, 2, 1, 0, 1], 'Timeout', 'ScenarioTimeout', 'INVALID'),
            ([3, 8], 'T_Junction', 'Sequence', 'RUNNING'),
            ([3, 8, 0], 'Wait', 'WaitForBlackboardVariable', 'RUNNING'),
            ([3, 8, 1], 'T_Junction', 'Parallel', 'INVALID'),
            ([3, 8, 1, 0], 'Timeout', 'ScenarioTimeoutTest', 'INVALID')]
    return {'preflight': {'scenario_tree_inventory': {'nodes': [
        {'path': path, 'name': name, 'type': 'example.' + kind, 'status': status}
        for path, name, kind, status in rows]}}}


def test_accepts_only_observed_inactive_t_junction():
    value = bundle()
    assert require_inactive_t_junction(value)['scenario'] == 'T_Junction'
    changed = copy.deepcopy(value)
    changed['preflight']['scenario_tree_inventory']['nodes'][2]['name'] = 'DynamicObjectCrossing'
    with pytest.raises(ValueError, match='T-junction'):
        require_inactive_t_junction(changed)
    changed = copy.deepcopy(value)
    changed['preflight']['scenario_tree_inventory']['nodes'][4]['status'] = 'RUNNING'
    with pytest.raises(ValueError, match='inactive'):
        require_inactive_t_junction(changed)


def test_rejects_multiple_scenarios_and_duplicate_paths():
    value = bundle()
    value['preflight']['scenario_tree_inventory']['nodes'].append(
        {'path': [2, 0, 3], 'name': 'other', 'type': 'example.Sequence', 'status': 'RUNNING'})
    with pytest.raises(ValueError, match='one T-junction'):
        require_inactive_t_junction(value)
    value = bundle()
    value['preflight']['scenario_tree_inventory']['nodes'].append(value['preflight']['scenario_tree_inventory']['nodes'][0])
    with pytest.raises(ValueError, match='duplicate'):
        require_inactive_t_junction(value)
