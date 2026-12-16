import copy
import pytest
from feedback_pipeline.pdm_comparison_assessment import DEFAULT_TOLERANCES, assess_comparisons
from feedback_pipeline.pdm_handoff_comparison import PDM_HANDOFF_FIELDS


def reports():
    zero = {name: 0. for name in DEFAULT_TOLERANCES}
    simple = [{'benchmark_source_frame': f, 'differences': []} for f in range(100, 160, 10)]
    tree = {'compared_fields_match': True, 'differences_truncated': False}
    return {'prefix': {'training_ready': False, 'handoff_source_frame': 100, 'prefix_controls': 10,
        'source_frame_range': [90, 99], 'streams': {name: {'source_calls': 2, 'target_calls': 2,
            'differing_frames': 0, 'first_difference': None} for name in ('background_speed', 'background_tm')}},
        'pdm_controls': {'training_ready': False, 'paired_controls': 60, 'control_differences': [],
            'pdm_handoff': {'planner_initializations_match': True, 'missing_fields': [], 'differing_fields': [],
                            'compared_fields': list(PDM_HANDOFF_FIELDS)}, 'max_direct_ego_errors': zero.copy()},
        'actor_motion': {'training_ready': False, 'paired_frames': 60, 'matched_actor_observations': 60,
            'control_differences': [], 'max_errors': zero.copy(), 'max_ego_errors': zero.copy(),
            'frames': [{'source_frame': f, 'matched': [{}], 'unmatched_source': [], 'unmatched_target': []}
                       for f in range(100, 160)]},
        't_junction': {'training_ready': False, 'samples': [{'benchmark_source_frame': f,
            'behavior': tree.copy(), 'criteria': tree.copy(), 'blocked_differences': []} for f in range(100, 160, 10)]},
        **{name: {'training_ready': False, 'samples': copy.deepcopy(simple)}
           for name in ('triggerer', 'lane', 'route_completion', 'in_route')}}


def test_passes_observed_checks_without_marking_training_ready():
    result = assess_comparisons(reports())
    assert result['status'] == 'observed_checks_passed'
    assert result['training_ready'] is False


def test_rejects_control_actor_and_scenario_mismatches():
    value = reports()
    value['pdm_controls']['control_differences'] = [{}]
    value['actor_motion']['max_errors']['position_m'] = .051
    value['lane']['samples'][0]['differences'] = [{'field': 'route_index'}]
    result = assess_comparisons(value)
    assert result['status'] == 'mismatch'
    assert len(result['reasons']) == 3


def test_missing_or_inconsistent_evidence_is_incomplete():
    value = reports()
    del value['actor_motion']['max_errors']['velocity_mps']
    assert assess_comparisons(value)['status'] == 'incomplete'
    value = reports()
    value['actor_motion']['matched_actor_observations'] = 1
    assert assess_comparisons(value)['status'] == 'incomplete'
    assert assess_comparisons({})['status'] == 'incomplete'
    with pytest.raises(ValueError, match='tolerances'):
        assess_comparisons(reports(), {'position_m': float('nan')})
