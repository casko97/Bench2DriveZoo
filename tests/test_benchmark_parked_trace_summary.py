import pytest
from feedback_pipeline.benchmark_parked_trace_summary import summarize_parked_spawns


def observed(ids, slots=1, truncated=False):
    return {'parked_actor_ids': {'items': ids, 'count': len(ids), 'truncated': truncated},
            'available_slots': {'items': [], 'count': slots, 'truncated': False}}


def event(kind, ident, seq, observation, frame=10, **extra):
    return {'kind': 'parked_spawn_' + kind, 'call_id': ident, 'sequence': seq,
            'observation': observation, 'frame': frame, **extra}


def test_reports_observed_deltas_without_claiming_batch_outcomes():
    rows = [event('begin', 0, 0, observed([], slots=1), request={'ego_actor_id': 3}),
            event('end', 0, 1, observed([42], slots=0), frame=11, method_error=None),
            event('begin', 1, 2, observed([42], slots=0))]
    result = summarize_parked_spawns(rows)
    assert result['calls'][0]['observed_added_parked_ids'] == [42]
    assert result['calls'][0]['available_slot_count_change'] == -1
    assert result['counts']['spanned_frames'] == 1 and result['unmatched_begin_ids'] == [1]
    assert result['replayable_journal'] is False and 'successful_batch' not in result['calls'][0]


def test_truncated_or_duplicate_ids_prevent_claiming_complete_delta():
    rows = [event('begin', 0, 0, observed([1], truncated=True)),
            event('end', 0, 1, observed([1, 2]), method_error=None),
            event('begin', 1, 2, observed([3, 3])),
            event('end', 1, 3, observed([3]), method_error=None)]
    result = summarize_parked_spawns(rows)
    assert result['calls'][0]['observed_added_parked_ids'] is None
    assert result['calls'][1]['observed_added_parked_ids'] is None
    assert result['counts']['truncated'] == 1 and result['counts']['unavailable_id_deltas'] == 2


def test_duplicate_or_out_of_order_boundaries_are_rejected():
    with pytest.raises(ValueError, match='duplicate'):
        summarize_parked_spawns([event('begin', 0, 0, observed([])), event('begin', 0, 1, observed([]))])
    with pytest.raises(ValueError, match='out of order'):
        summarize_parked_spawns([event('begin', 0, 3, observed([])), event('end', 0, 2, observed([]))])
