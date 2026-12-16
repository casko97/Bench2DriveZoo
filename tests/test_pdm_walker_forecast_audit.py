import pytest

from feedback_pipeline.pdm_walker_forecast_audit import audit_walker_forecast


def decision(source, target, forecast=True):
    return {'source_frame': source, 'target_frame': target, 'policy_diagnostic': {
        'walker_hazard': False, 'walker_affecting_id': None,
        'walker_forecast': {'available_walkers': [{'id': 8, 'type': 'walker.pedestrian.0007'}],
                            'forecast_walker_ids': [8] if forecast else [],
                            'forecast_lengths': [40] if forecast else []}}}


def test_audit_uses_explicit_mapping_and_consecutive_frames():
    report = {'training_ready': False, 'diagnostic_actor_mapping': {'2': 8},
              'diagnostic_pdm_decisions': [decision(100, 500), decision(101, 501, False)]}
    result = audit_walker_forecast(report, 2)
    assert result['walker_available_count'] == 2 and result['walker_forecast_count'] == 1
    assert result['observations'][0]['forecast_length'] == 40
    report['diagnostic_pdm_decisions'][1]['target_frame'] = 503
    with pytest.raises(ValueError, match='not consecutive'):
        audit_walker_forecast(report, 2)


def test_audit_rejects_forecast_for_unobserved_actor():
    row = decision(1, 2)
    row['policy_diagnostic']['walker_forecast']['available_walkers'] = []
    with pytest.raises(ValueError, match='invalid walker forecast'):
        audit_walker_forecast({'training_ready': False, 'diagnostic_actor_mapping': {'2': 8},
                               'diagnostic_pdm_decisions': [row]}, 2)
