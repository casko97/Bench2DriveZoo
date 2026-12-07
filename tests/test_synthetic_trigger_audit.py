import pytest

from feedback_pipeline.controlled_reactive_boundary import digest, make_boundary
from feedback_pipeline.synthetic_trigger_audit import audit_synthetic_trigger


def sample():
    journal = {'schema': 'controlled-tm-settings-batch-prefix-v2', 'replayable_benchmark_journal': False,
               'frames': [{'control': {'brake': 1.}}]}
    boundary = make_boundary(episode_id=1, frame=10, elapsed_seconds=.5, journal=journal,
        source_ids={'expert': 10, 'traffic_new': 11}, auxiliary_id=12,
        provider_cache={'version': 1, 'actors': [{'source_actor_id': n} for n in (10, 11, 12)]},
        road_membership={'version': 1}, road_inputs={'version': 1, 'source_actor_id': 11},
        source_prefix=[{}], initial_weather={}, fixed_props=[], identity={}, actor_attributes={})
    event = {'type': 'outside_route_lanes_infraction', 'route': {'synthetic': True},
             'evidence': {'details': {'synthetic': True}}, 'frame': 12, 'simulation_time_seconds': .6,
             '_checkpoint': {'status': 'captured', 'frame': 10, 'episode_id': 1, 'sha256': digest(boundary),
                             'actual_before_seconds': .1, 'simulation_time_seconds': .5, 'trigger_time_seconds': .6}}
    report = {'trigger_scope': 'synthetic callback with one explicitly captured controlled candidate',
              'trigger_frame': 12, 'trigger_selected_frame': 10, 'trigger_requested_before_seconds': .1,
              'trigger_actual_before_seconds': .1, 'controlled_boundary_sha256': digest(boundary)}
    rows = [{'frame': 10, 'elapsed_seconds': .5}, {'frame': 11, 'elapsed_seconds': .55},
            {'frame': 12, 'elapsed_seconds': .6}]
    return report, event, boundary, rows


def test_synthetic_selection_matches_recorded_timing_and_digest():
    report, event, boundary, rows = sample()
    result = audit_synthetic_trigger(report, event, boundary, rows, 1)
    assert result['trigger_frame'] == 12
    assert result['actual_before_seconds'] == pytest.approx(.1)


@pytest.mark.parametrize('which', ['digest', 'event', 'time', 'lookback'])
def test_rejects_mismatched_selection(which):
    report, event, boundary, rows = sample()
    if which == 'digest':
        event['_checkpoint']['sha256'] = 'incorrect'
    elif which == 'event':
        event['evidence']['details']['synthetic'] = False
    elif which == 'time':
        rows[-1]['elapsed_seconds'] = .7
    else:
        report['trigger_requested_before_seconds'] = .2
    with pytest.raises(ValueError):
        audit_synthetic_trigger(report, event, boundary, rows, 1)
