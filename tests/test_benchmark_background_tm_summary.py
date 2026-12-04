import pytest
from feedback_pipeline.benchmark_background_tm_summary import summarize_background_tm


def begin(ident, sequence, method='set_desired_speed', actor=4, frame=10):
    return {'kind': 'background_tm_begin', 'call_id': ident, 'sequence': sequence, 'method': method,
            'frame': frame, 'args': [{'actor_id': actor}, 20.0], 'kwargs': {}}


def end(ident, sequence, method='set_desired_speed', frame=10, error=None):
    return {'kind': 'background_tm_end', 'call_id': ident, 'sequence': sequence, 'method': method,
            'frame': frame, 'result': None, 'method_error': error}


def test_summarizes_paired_calls_and_unmatched_entries():
    result = summarize_background_tm([begin(0, 0), end(0, 1, frame=11), begin(1, 2, actor=5),
                                      end(2, 3, error={'type': 'RuntimeError'})])
    assert result['counts']['calls'] == 1
    assert result['counts']['spanned_frames'] == 1
    assert result['calls_by_method'] == {'set_desired_speed': 1}
    assert result['actor_ids'] == [4]
    assert result['unmatched_begin_ids'] == [1]
    assert result['unmatched_end_ids'] == [2]
    assert result['replayable_journal'] is False


def test_rejects_duplicate_out_of_order_or_mismatched_methods():
    with pytest.raises(ValueError, match='duplicate'):
        summarize_background_tm([begin(0, 0), begin(0, 1)])
    with pytest.raises(ValueError, match='out of order'):
        summarize_background_tm([begin(0, 2), end(0, 1)])
    with pytest.raises(ValueError, match='method changed'):
        summarize_background_tm([begin(0, 0), end(0, 1, method='set_path')])


def test_reports_failed_call_and_unreliable_frame_span():
    failure = {'type': 'RuntimeError', 'message': 'failed'}
    result = summarize_background_tm([begin(0, 0, frame=10), end(0, 1, frame=9, error=failure)])
    assert result['counts']['method_errors'] == 1
    assert result['counts']['unknown_or_negative_frame_spans'] == 1
    assert result['calls'][0]['method_error'] == failure
