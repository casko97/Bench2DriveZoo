import pytest
from feedback_pipeline.benchmark_background_speed_compare import compare_speed_trace


class Behavior:
    def _set_actors_speed(self):
        for actor, percentage in self._actors_speed_perc.items():
            speed = self._ego_target_speed * percentage / 100
            if self._scenario_max_speed:
                speed = min(speed, self._scenario_max_speed)
            self._tm.set_desired_speed(actor, min(speed, 90))


def rows():
    return [
        {'kind': 'background_speed_begin', 'call_id': 0, 'thread_id': 1, 'source_sha256': 'x', 'frame': 9,
         'state': {'version': 1, 'ego_target_speed': 60, 'scenario_max_speed': 0,
                   'actors': [{'source_actor_id': 4, 'percentage': 50}]}},
        {'kind': 'background_tm_begin', 'call_id': 3, 'thread_id': 2, 'method': 'set_desired_speed',
         'args': [{'actor_id': 9}, 99], 'kwargs': {}},
        {'kind': 'background_tm_begin', 'call_id': 4, 'thread_id': 1, 'method': 'set_desired_speed',
         'args': [{'actor_id': 4}, 30], 'kwargs': {}},
        {'kind': 'background_tm_end', 'call_id': 4, 'thread_id': 1, 'method': 'set_desired_speed',
         'method_error': None},
        {'kind': 'background_speed_end', 'call_id': 0, 'thread_id': 1, 'frame': 9, 'method_error': None},
    ]


def test_replays_captured_inputs_and_filters_other_threads():
    result = compare_speed_trace(rows(), Behavior, 'x')
    assert (result['boundaries'], result['commands_compared'], result['mismatched_boundaries']) == (1, 1, 0)
    assert result['replayable_checkpoint'] is False


def test_reports_command_mismatch_and_error():
    events = rows()
    events[2]['args'][1] = 31
    events[3]['method_error'] = {'type': 'RuntimeError'}
    result = compare_speed_trace(events, Behavior, 'x')
    assert result['mismatched_boundaries'] == 1
    assert len(result['method_errors']) == 1


def test_rejects_bad_source_or_missing_boundaries():
    with pytest.raises(ValueError, match='source hash'):
        compare_speed_trace(rows(), Behavior, 'other')
    with pytest.raises(ValueError, match='unmatched speed begin'):
        compare_speed_trace(rows()[:-1], Behavior, 'x')
    events = rows()
    del events[3]
    with pytest.raises(ValueError, match='unmatched TM begin'):
        compare_speed_trace(events, Behavior, 'x')
