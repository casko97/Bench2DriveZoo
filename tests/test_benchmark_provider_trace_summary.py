import pytest
from feedback_pipeline.benchmark_provider_trace_summary import summarize_provider_trace, compare_provider_throughput


def frame(number, wall):
    return {'frame': number, 'end_frame': number, 'wall_time_ns': wall, 'failures': []}


def event(kind, ident, seq, frame_id, wall, method='handle_actor_batch', parent=None, **extra):
    return {'kind': 'provider_mutation_' + kind, 'call_id': ident, 'sequence': seq,
            'frame': frame_id, 'wall_time_ns': wall, 'method': method, 'parent_call_id': parent, **extra}


def test_reports_nested_calls_frame_spans_and_unmatched_records():
    rows = [event('begin', 0, 0, 10, 1_000_000_000, method='request_new_actors', request={}),
            event('begin', 1, 1, 10, 1_100_000_000, parent=0, request={'commands': {'truncated': True}, 'tick': False}),
            event('end', 1, 2, 12, 1_300_000_000, parent=0, error=None, actors_returned={'count': 2}),
            event('end', 0, 3, 12, 1_400_000_000, method='request_new_actors', error=None, actors_returned={'count': 2}),
            event('begin', 2, 4, 12, 1_500_000_000, method='remove_actor_by_id', request={})]
    result = summarize_provider_trace(rows, [frame(10, 1_000_000_000), frame(11, 2_000_000_000)],
                                      {'scenario': 'route', 'provider_mutation_trace': True})
    assert result['method_counts']['handle_actor_batch']['spanned_frames'] == 1
    assert result['method_counts']['handle_actor_batch']['truncated'] == 1
    assert result['method_counts']['handle_actor_batch']['tick_false'] == 1
    assert result['calls'][1]['parent_call_id'] == 0 and result['calls'][1]['frame_span'] == 2
    assert result['unmatched_begin_ids'] == [2] and result['unmatched_end_ids'] == []
    assert result['frame_timing']['sampled_intervals_per_wall_second'] == 1.0
    assert result['replayable_journal'] is False


def test_rejects_mismatched_call_identity_and_handles_no_wall_clock():
    rows = [event('begin', 0, 0, 1, 2, request={}), event('end', 0, 1, 2, 3, method='other', error=None)]
    with pytest.raises(ValueError, match='inconsistent'):
        summarize_provider_trace(rows, [frame(1, 1)], {})
    result = summarize_provider_trace([], [frame(1, 1)], {})
    assert result['frame_timing']['sampled_intervals_per_wall_second'] is None


def test_throughput_comparison_does_not_claim_causality():
    a = {'frame_timing': {'sampled_intervals_per_wall_second': 2.}}
    b = {'frame_timing': {'sampled_intervals_per_wall_second': 1.}}
    result = compare_provider_throughput(a, b, {'provider_mutation_trace': False, 'scenario': 'route'},
                                         {'provider_mutation_trace': True, 'scenario': 'route'})
    assert result['enabled_over_control_throughput_ratio'] == .5
    assert 'do not isolate' in result['interpretation'] and result['missing_recorded_settings']


def test_existing_single_spawn_counts_do_not_assume_failure_cause():
    rows = [{'kind': 'spawn_attempt'}, {'kind': 'spawn_attempt'},
            {'kind': 'spawn_result', 'actor_id': 3, 'error': None},
            {'kind': 'spawn_result', 'actor_id': None, 'error': None}]
    result = summarize_provider_trace(rows, [frame(1, 1)], {})
    assert result['existing_single_spawn_trace'] == {'attempt_records': 2, 'result_records': 2,
        'results_with_actor_id': 1, 'results_without_actor_id': 1, 'exception_results': 0}


def test_throughput_comparison_flags_background_instrumentation_difference():
    a = {'frame_timing': {'sampled_intervals_per_wall_second': 1.}}
    result = compare_provider_throughput(a, a, {'background_destruction_trace': False},
                                         {'background_destruction_trace': True})
    assert result['recorded_setting_differences']['background_destruction_trace'] == [False, True]


def test_throughput_comparison_flags_parked_instrumentation_difference():
    sample = {'frame_timing': {'sampled_intervals_per_wall_second': 1.}}
    result = compare_provider_throughput(sample, sample, {'parked_mutation_trace': False},
                                         {'parked_mutation_trace': True})
    assert result['recorded_setting_differences']['parked_mutation_trace'] == [False, True]


def test_throughput_comparison_flags_background_rpc_instrumentation_difference():
    sample = {'frame_timing': {'sampled_intervals_per_wall_second': 1.}}
    result = compare_provider_throughput(sample, sample, {'background_rpc_trace': False},
                                         {'background_rpc_trace': True})
    assert result['recorded_setting_differences']['background_rpc_trace'] == [False, True]
