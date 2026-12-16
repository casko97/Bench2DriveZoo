import copy
import pytest
from feedback_pipeline.benchmark_scenario_inventory_compare import compare_scenario_inventories


def inventory():
    return {'schema': 'feedback-scenario-tree-inventory-v1', 'same_frame': True,
            'matches_candidate_frame': True, 'truncated': False, 'errors': [],
            'nodes': [{'path': [], 'name': 'root', 'type': 'parallel', 'status': 'RUNNING', 'child_count': 1,
                       'state_observation': {'status': 'unsupported'}},
                      {'path': [0], 'name': 'distance', 'type': 'distance', 'status': 'RUNNING', 'child_count': 0,
                       'state_observation': {'status': 'observed', 'state': {'distance': 1.0}}}],
            'blocked_timeout_observation': {'status': 'observed', 'timeout_path': [0],
                                            'blocked_test_path': [1], 'state': {'elapsed': 1.0}}}


def test_match_still_does_not_validate_unobserved_state():
    source = inventory()
    result = compare_scenario_inventories(source, copy.deepcopy(source))
    assert result['observed_fields_match'] and not result['scenario_state_validated']
    assert len(result['unobserved_nodes']) == 1 and result['observed_node_paths'] == [[0]]


def test_equal_compared_fields_do_not_certify_an_unobserved_coupled_state():
    source = inventory()
    source['blocked_timeout_observation'] = {'status': 'unsupported', 'reason': 'timeout inactive'}
    result = compare_scenario_inventories(source, copy.deepcopy(source))
    assert result['compared_fields_match'] is True
    assert result['observed_fields_match'] is False
    assert result['coupled_blocked_timeout_observed'] is False
    assert result['scenario_state_validated'] is False


def test_reports_topology_and_component_state_differences():
    source, target = inventory(), inventory()
    target['nodes'][1]['state_observation']['state']['distance'] = 1.5
    target['blocked_timeout_observation']['state']['elapsed'] = 2.0
    target['nodes'][0]['status'] = 'SUCCESS'
    result = compare_scenario_inventories(source, target)
    assert not result['observed_fields_match']
    assert {item['field'] for item in result['differences']} == {
        'node[].status', 'node[0].state.distance', 'blocked_timeout.state.elapsed'}


def test_rejects_duplicate_paths_and_missing_state():
    target = inventory()
    target['nodes'].append(copy.deepcopy(target['nodes'][0]))
    with pytest.raises(ValueError, match='duplicate'):
        compare_scenario_inventories(inventory(), target)
    target = inventory()
    del target['nodes'][1]['state_observation']['state']
    with pytest.raises(ValueError, match='state is missing'):
        compare_scenario_inventories(inventory(), target)


def test_partial_background_fields_are_compared_but_do_not_validate_node():
    source, target = inventory(), inventory()
    source['nodes'][0]['state_observation'] = {'status': 'partial', 'state': {'rng': [1, 2]}}
    target['nodes'][0]['state_observation'] = copy.deepcopy(source['nodes'][0]['state_observation'])
    report = compare_scenario_inventories(source, target)
    assert report['observed_fields_match'] and report['partially_observed_node_paths'] == [[]]
    assert len(report['unobserved_nodes']) == 1 and not report['scenario_state_validated']
    target['nodes'][0]['state_observation']['state']['rng'][1] = 3
    assert not compare_scenario_inventories(source, target)['observed_fields_match']


def test_asymmetric_partial_observation_is_not_reported_as_match():
    source, target = inventory(), inventory()
    source['nodes'][0]['state_observation'] = {'status': 'partial', 'state': {'rng': [1, 2]}}
    result = compare_scenario_inventories(source, target)
    assert not result['observed_fields_match']
    assert any(item['field'] == 'node[].state_observation_status' for item in result['differences'])
