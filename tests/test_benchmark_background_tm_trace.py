import pytest

from feedback_pipeline.benchmark_background_tm_trace import BackgroundTrafficManagerTrace


class Records:
    def __init__(self):
        self.records = []

    def emit(self, kind, **fields):
        self.records.append(dict(kind=kind, **fields))


class Actor:
    id = 42


class Location:
    x, y, z = 1.0, 2.0, 3.0


def test_proxy_records_arguments_results_and_preserves_calls():
    records, calls = Records(), []

    class Manager:
        def set_path(self, actor, path):
            calls.append((actor, path))
            return None

        def set_desired_speed(self, actor, speed):
            calls.append((actor, speed))
            return 'ok'

    class Behavior:
        def __init__(self, tm):
            self._tm = tm
            self._tm.set_desired_speed(Actor(), 1)

    tracer = BackgroundTrafficManagerTrace(records, lambda: {'frame': 10, 'elapsed_seconds': .5})
    tracer.install(Behavior)
    behavior = Behavior(Manager())
    assert not records.records  # Calls in the original constructor are outside the proxy.
    actor, path = Actor(), [Location()]
    assert behavior._tm.set_path(actor, path) is None
    assert behavior._tm.set_desired_speed(actor, 15.0) == 'ok'
    assert calls == [(calls[0][0], 1), (actor, path), (actor, 15.0)]
    assert [row['kind'] for row in records.records] == [
        'background_tm_begin', 'background_tm_end', 'background_tm_begin', 'background_tm_end']
    assert records.records[0]['args'] == [{'actor_id': 42}, [{'location': [1., 2., 3.]}]]
    assert records.records[2]['args'] == [{'actor_id': 42}, 15.0]
    assert records.records[3]['result'] == 'ok'
    assert records.records[0]['call_id'] == records.records[1]['call_id'] == 0
    with pytest.raises(ValueError, match='already installed'):
        tracer.install(Behavior)


def test_proxy_propagates_method_errors_and_reports_unserializable_arguments():
    records = Records()

    class Manager:
        def failing(self, value):
            raise RuntimeError('tm failed')

    proxy = BackgroundTrafficManagerTrace(records, lambda: {'frame': 2, 'elapsed_seconds': .1}).proxy(Manager())
    with pytest.raises(RuntimeError, match='tm failed'):
        proxy.failing(object())
    assert records.records[0]['kind'] == 'trace_error'
    assert records.records[1]['args'] is None
    assert records.records[2]['method_error'] == {'type': 'RuntimeError', 'message': 'tm failed'}


def test_context_failure_does_not_prevent_call():
    records = Records()

    class Manager:
        def execute(self):
            return 7

    proxy = BackgroundTrafficManagerTrace(records, lambda: {}).proxy(Manager())
    assert proxy.execute() == 7
    assert sum(row['kind'] == 'trace_error' for row in records.records) == 2
    assert next(row for row in records.records if row['kind'] == 'background_tm_begin')['frame'] is None
