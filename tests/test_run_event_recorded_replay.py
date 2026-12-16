from pathlib import Path
import pytest
from scripts.run_event_recorded_replay import (REQUIRED_TRACES, replay_environment, validate_route,
                                              compare_candidate_inventory)


def settings():
    result = {key: True for key in REQUIRED_TRACES}
    result.update(process_seed='3', python_hash_seed='3', sensor_noise_seed='4', traffic_manager_seed='5',
                  scenario='RouteScenario_42', map='Carla/Maps/Town02')
    return result


def test_replay_environment_preserves_source_seeds_and_removes_pdm_takeover():
    env = replay_environment({'FEEDBACK_DIAGNOSTIC_PDM_FRAME': '7'}, settings(),
                             Path('/tmp/source'), Path('/tmp/replay'), 100, 30000, 50000)
    assert env['FEEDBACK_RANDOM_SEED'] == '3' and env['CARLA_SENSOR_NOISE_SEED'] == '4'
    assert env['TRAFFIC_MANAGER_SEED'] == '5' and env['FEEDBACK_CONTROL_REPLAY_UNTIL_FRAME'] == '160'
    assert env['FEEDBACK_CONTROL_REPLAY_CAMERA_FRAME'] == '100'
    assert env['FEEDBACK_ACTOR_MUTATION_TRACE'] == '1' and env['FEEDBACK_CAPTURE_WINDOWS'] == '0'
    assert 'FEEDBACK_DIAGNOSTIC_PDM_FRAME' not in env
    incomplete = settings()
    incomplete['actor_mutation_trace'] = False
    with pytest.raises(ValueError, match='lacks tracing'):
        replay_environment({}, incomplete, Path('/tmp/source'), Path('/tmp/replay'), 100, 1, 2)
    incomplete = settings()
    incomplete['python_hash_seed'] = '8'
    with pytest.raises(ValueError, match='hash seeds differ'):
        replay_environment({}, incomplete, Path('/tmp/source'), Path('/tmp/replay'), 100, 1, 2)
    unsupported = settings()
    unsupported['diagnostic_tm_hybrid_disabled'] = True
    with pytest.raises(ValueError, match='hybrid-disabled'):
        replay_environment({}, unsupported, Path('/tmp/source'), Path('/tmp/replay'), 100, 1, 2)


def test_route_validation_rejects_wrong_route_or_town(tmp_path):
    path = tmp_path / 'routes.xml'
    path.write_text('<routes><route id="42" town="Town02" /></routes>')
    validate_route(path, settings())
    path.write_text('<routes><route id="42" town="Town03" /></routes>')
    with pytest.raises(ValueError, match='route ID or town'):
        validate_route(path, settings())


def test_candidate_inventory_requires_alignment_and_reports_state_differences():
    import copy
    inventory = {'schema': 'feedback-scenario-tree-inventory-v1', 'nodes': [
        {'path': [], 'name': 'root', 'type': 'test.Root', 'status': 'RUNNING', 'child_count': 0}],
        'same_frame': True, 'matches_candidate_frame': True, 'truncated': False, 'errors': []}
    source = {'candidate_frame': 100, 'preflight': {'scenario_tree_inventory': inventory}}
    records = [{'kind': 'replayed_control', 'source_frame': 100, 'frame': 200},
               {'kind': 'replay_scenario_tree', 'source_frame': 100, 'frame': 200,
                'inventory': copy.deepcopy(inventory)}]
    assert compare_candidate_inventory(source, records)['compared_fields_match']
    records[1]['inventory']['nodes'][0]['status'] = 'FAILURE'
    assert not compare_candidate_inventory(source, records)['compared_fields_match']
    records[1]['frame'] = 201
    with pytest.raises(ValueError, match='missing or ambiguous'):
        compare_candidate_inventory(source, records)
def test_unsupported_diagnostic_override_is_narrow_and_opt_in():
    from scripts.run_event_recorded_replay import allows_unsupported_diagnostic
    case = {'status': 'ineligible', 'reasons': ['unhandled walker control before boundary']}
    assert not allows_unsupported_diagnostic(case, False)
    assert allows_unsupported_diagnostic(case, True)
    case['reasons'].append('missing required window frames')
    assert not allows_unsupported_diagnostic(case, True)
    assert not allows_unsupported_diagnostic({'status': 'ineligible', 'reasons': []}, True)

