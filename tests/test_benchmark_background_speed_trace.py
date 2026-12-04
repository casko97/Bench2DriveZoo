import pytest
from feedback_pipeline.benchmark_background_speed_trace import BackgroundSpeedTrace


class Actor:
    id = 12


class Sink:
    def __init__(self):
        self.records = []

    def emit(self, kind, **fields):
        self.records.append({'kind': kind, **fields})


def test_method_wrapper_captures_ordered_state_and_preserves_return():
    class Behavior:
        def _set_actors_speed(self):
            return 'result'

    sink = Sink()
    tracer = BackgroundSpeedTrace(sink, lambda: {'frame': 3, 'elapsed_seconds': .1})
    tracer.install(Behavior)
    behavior = Behavior()
    behavior._actors_speed_perc = {Actor(): 55}
    behavior._ego_target_speed, behavior._scenario_max_speed = 60, 0
    assert behavior._set_actors_speed() == 'result'
    assert [r['kind'] for r in sink.records] == ['background_speed_begin', 'background_speed_end']
    assert sink.records[0]['state']['actors'] == [{'source_actor_id': 12, 'percentage': 55}]
    assert sink.records[0]['source_sha256'] == tracer.source_sha256
    assert sink.records[0]['thread_id'] == sink.records[1]['thread_id']
    with pytest.raises(ValueError, match='already wrapped'):
        tracer.install(Behavior)


def test_capture_failure_reports_error_and_does_not_hide_method_failure():
    class Behavior:
        def _set_actors_speed(self):
            raise RuntimeError('method failed')

    sink = Sink()
    BackgroundSpeedTrace(sink, lambda: {'frame': 3, 'elapsed_seconds': .1}).install(Behavior)
    with pytest.raises(RuntimeError, match='method failed'):
        Behavior()._set_actors_speed()
    assert sink.records[0]['kind'] == 'trace_error'
    assert sink.records[1]['state'] is None
    assert sink.records[2]['method_error']['message'] == 'method failed'
