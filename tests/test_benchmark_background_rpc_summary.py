import pytest
from feedback_pipeline.benchmark_background_rpc_summary import summarize_background_rpc


def begin(call_id, seq, actor_id, frame=10):
    return {'kind': 'background_rpc_begin', 'call_id': call_id, 'sequence': seq, 'frame': frame,
            'source_sha256': 'digest', 'actor': {'id': actor_id, 'type': 'vehicle.test'}}


def end(call_id, seq, actor_id, destroy, **kwargs):
    return {'kind': 'background_rpc_end', 'call_id': call_id, 'sequence': seq, 'frame': 10,
            'actor': {'id': actor_id, 'type': 'vehicle.test'}, 'autopilot': {'issued': True},
            'destroy': destroy, 'method_error': None, 'swallowed_runtime_error': None, **kwargs}


def test_distinguishes_rpc_return_values_and_correlates_same_id():
    rows = [begin(0, 0, 1), end(0, 1, 1, {'issued': True, 'response': {'type': 'bool', 'value': True}}),
            begin(1, 2, 2), end(1, 3, 2, {'issued': True, 'response': {'type': 'bool', 'value': False}}),
            begin(2, 4, 3), end(2, 5, 3, {'issued': False}),
            {'kind': 'actor_no_longer_observed', 'frame': 11, 'offset': 1, 'actor': {'id': 1}}]
    result = summarize_background_rpc(rows)
    assert result['counts']['destroy_returned_true'] == result['counts']['destroy_returned_false'] == 1
    assert result['counts']['destroy_not_issued'] == 1
    assert result['counts']['same_id_has_disappearance_observation'] == 1
    assert result['counts']['same_id_has_later_disappearance'] == 1
    assert result['calls'][0]['actor_before']['id'] == 1
    assert result['calls'][0]['matching_disappearance_observations'] == [{'frame': 11, 'offset': 1}]
    assert result['replayable_journal'] is False


def test_marks_swallowed_exception_and_unmatched_call():
    error = end(0, 1, 1, {'issued': True})
    error['swallowed_runtime_error'] = {'phase': 'destroy', 'type': 'RuntimeError', 'message': 'dead'}
    result = summarize_background_rpc([begin(0, 0, 1), error, begin(1, 2, 2)])
    assert result['counts']['destroy_no_boolean_return'] == result['counts']['swallowed_runtime_errors'] == 1
    assert result['unmatched_begin_ids'] == [1]


def test_rejects_mismatched_identity_or_duplicate_call():
    with pytest.raises(ValueError, match='actor ID changed'):
        summarize_background_rpc([begin(0, 0, 1), end(0, 1, 2, {})])
    with pytest.raises(ValueError, match='duplicate'):
        summarize_background_rpc([begin(0, 0, 1), begin(0, 1, 1)])
