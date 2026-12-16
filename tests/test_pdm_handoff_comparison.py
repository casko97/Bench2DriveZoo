from feedback_pipeline.pdm_handoff_comparison import compare_pdm_handoff


def test_handoff_exposes_different_planner_initialization_and_route():
    partial = {'policy_diagnostic': {'speed': 5., 'route': [[1., 2.]],
               'planner_alignment': {'initialization': {'reanchored': True, 'index_after': 10}}}}
    full = {'policy_diagnostic': {'speed': 5., 'route': [[3., 4.]],
            'planner_alignment': {'initialization': {'reanchored': False, 'index_after': 15}}}}
    result = compare_pdm_handoff(partial, full)
    assert result['planner_initializations_match'] is False
    assert result['differing_fields'] == ['route']
    assert 'target_point' in result['missing_fields']


def test_missing_initialization_is_not_treated_as_equal():
    result = compare_pdm_handoff({}, {})
    assert result['planner_initializations_match'] is None
