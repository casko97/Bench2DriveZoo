import pytest

from scripts.audit_benchmark_event_prefix import audit_spans


def test_reports_cross_frame_spawn_without_attributing_cause():
    rows = [
        {'kind': 'spawn_recipe_begin', 'call_id': 0, 'frame': 14, 'sequence': 0, 'request': {'tick': True}},
        {'kind': 'spawn_recipe_end', 'call_id': 0, 'frame': 15, 'sequence': 1},
        {'kind': 'batch_rpc_begin', 'call_id': 0, 'frame': 20, 'sequence': 2, 'do_tick': False},
        {'kind': 'batch_rpc_end', 'call_id': 0, 'frame': 20, 'sequence': 3},
        {'kind': 'spawn_recipe_begin', 'call_id': 1, 'frame': 21, 'sequence': 4, 'request': {'tick': False}},
        {'kind': 'spawn_recipe_end', 'call_id': 1, 'frame': 22, 'sequence': 5},
    ]
    spans, issues = audit_spans(rows, 21)
    assert not issues and len(spans) == 2
    assert spans[0]['requested_tick'] is True and spans[0]['begin_frame'] == 14 and spans[0]['end_frame'] == 15
    assert spans[1]['requested_tick'] is False and spans[1]['crosses_candidate'] is True


def test_flags_ambiguous_and_reversed_spans():
    begin = {'kind': 'batch_rpc_begin', 'call_id': 4, 'frame': 10, 'sequence': 2, 'do_tick': False}
    end = {'kind': 'batch_rpc_end', 'call_id': 4, 'frame': 10, 'sequence': 3}
    assert audit_spans([begin, end, end], 10)[1][0]['reason'] == 'missing or ambiguous framed end'
    with pytest.raises(ValueError, match='invalid observed operation span'):
        audit_spans([begin, dict(end, frame=9)], 10)
