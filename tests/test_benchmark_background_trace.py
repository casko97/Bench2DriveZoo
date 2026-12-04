from types import SimpleNamespace
import pytest
from feedback_pipeline.benchmark_background_trace import BackgroundDestructionTrace


class Sink:
    def __init__(self):
        self.rows = []
    def emit(self, kind, **fields):
        self.rows.append({'kind': kind, **fields})


def context():
    return {'frame': 10, 'elapsed_seconds': 0.5}


def test_traces_actor_state_without_changing_original_result():
    class Behavior:
        _tm_port = 8000
        def _destroy_actor(self, actor):
            actor.is_alive = False
            return 'original result'
    sink = Sink()
    tracer = BackgroundDestructionTrace(sink, context)
    tracer.install(Behavior)
    actor = SimpleNamespace(id=12, type_id='vehicle.example', is_alive=True)
    assert Behavior()._destroy_actor(actor) == 'original result'
    assert [row['kind'] for row in sink.rows] == ['background_destroy_begin', 'background_destroy_end']
    assert sink.rows[0]['actor'] == {'id': 12, 'type': 'vehicle.example', 'alive': True}
    assert sink.rows[1]['actor']['alive'] is False
    assert sink.rows[0]['observed_tm_port'] == 8000 and sink.rows[1]['method_error'] is None
    assert sink.rows[0]['call_id'] == sink.rows[1]['call_id']
    with pytest.raises(ValueError, match='already installed'):
        tracer.install(Behavior)


def test_original_exception_propagates_and_is_recorded():
    class Behavior:
        def _destroy_actor(self, actor):
            raise ValueError('original failure')
    sink = Sink()
    BackgroundDestructionTrace(sink, context).install(Behavior)
    with pytest.raises(ValueError, match='original failure'):
        Behavior()._destroy_actor(SimpleNamespace(id=1, type_id='vehicle.example', is_alive=True))
    assert sink.rows[-1]['method_error'] == {'type': 'ValueError', 'message': 'original failure'}


def test_swallowed_failure_is_not_reported_as_confirmed_destroy():
    class Behavior:
        def _destroy_actor(self, actor):
            try:
                raise RuntimeError('server error swallowed by behavior')
            except RuntimeError:
                pass
    sink = Sink()
    BackgroundDestructionTrace(sink, context).install(Behavior)
    Behavior()._destroy_actor(SimpleNamespace(id=1, type_id='vehicle.example', is_alive=True))
    assert sink.rows[-1]['method_error'] is None and sink.rows[-1]['actor']['alive'] is True
    assert 'destroy_succeeded' not in sink.rows[-1]


def test_observation_or_trace_failures_do_not_change_method_behavior():
    class Actor:
        id = 1
        type_id = 'vehicle.example'
        @property
        def is_alive(self):
            raise RuntimeError('liveness unavailable')
    class Behavior:
        @property
        def _tm_port(self):
            raise RuntimeError('port unavailable')
        def _destroy_actor(self, actor):
            return 7
    sink = Sink()
    BackgroundDestructionTrace(sink, context).install(Behavior)
    assert Behavior()._destroy_actor(Actor()) == 7
    assert sink.rows[0]['actor']['alive'] is None and 'alive_error' in sink.rows[0]['actor']
    assert sink.rows[0]['observed_tm_port'] is None
    broken_sink = SimpleNamespace(emit=lambda *args, **kwargs: (_ for _ in ()).throw(RuntimeError('trace failed')))
    class Another:
        def _destroy_actor(self, actor):
            return 8
    BackgroundDestructionTrace(broken_sink, lambda: None).install(Another)
    assert Another()._destroy_actor(Actor()) == 8
