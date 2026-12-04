import pytest
from feedback_pipeline.benchmark_background_trace_summary import summarize_background_destruction


def event(kind, ident, seq, actor, frame=10, **extra):
    return {'kind': 'background_destroy_' + kind, 'call_id': ident, 'sequence': seq,
            'actor': actor, 'frame': frame, **extra}


def test_correlates_ids_without_concluding_rpc_success():
    alive = {'id': 42, 'type': 'vehicle.test', 'alive': True}
    dead = {'id': 42, 'type': 'vehicle.test', 'alive': False}
    rows = [event('begin', 0, 0, alive, observed_tm_port=8000),
            event('end', 0, 1, dead, frame=11, method_error=None),
            {'kind': 'actor_no_longer_observed', 'frame': 12, 'offset': 2, 'actor': {'id': 42}},
            event('begin', 1, 2, dead), event('end', 1, 3, dead, method_error=None),
            event('begin', 2, 4, alive)]
    result = summarize_background_destruction(rows)
    assert result['counts']['observed_alive_then_dead'] == 1
    assert result['counts']['already_observed_dead'] == 1
    assert result['counts']['same_id_has_disappearance_observation'] == 2
    assert result['calls'][0]['matching_disappearance_observations'] == [{'frame': 12, 'offset': 2}]
    assert result['unmatched_begin_ids'] == [2] and result['replayable_journal'] is False
    assert 'destroy_succeeded' not in result['calls'][0]


def test_unknown_liveness_and_method_error_remain_visible():
    before = {'id': 1, 'type': 'vehicle.test', 'alive': None, 'alive_error': 'unavailable'}
    after = {'id': 1, 'type': 'vehicle.test', 'alive': True}
    result = summarize_background_destruction([event('begin', 0, 0, before),
        event('end', 0, 1, after, method_error={'type': 'ValueError', 'message': 'failed'})])
    assert result['counts']['unknown_liveness'] == result['counts']['method_errors'] == 1
    assert result['calls'][0]['observation_errors'] == {'before_alive_error': 'unavailable'}


def test_rejects_mismatched_actor_identity_or_duplicate_calls():
    a = {'id': 1, 'type': 'vehicle.test', 'alive': True}
    b = {'id': 2, 'type': 'vehicle.test', 'alive': False}
    with pytest.raises(ValueError, match='actor ID changed'):
        summarize_background_destruction([event('begin', 0, 0, a), event('end', 0, 1, b)])
    with pytest.raises(ValueError, match='duplicate'):
        summarize_background_destruction([event('begin', 0, 0, a), event('begin', 0, 1, a)])
