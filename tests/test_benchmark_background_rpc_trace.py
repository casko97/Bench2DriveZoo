from types import SimpleNamespace
import pytest
from feedback_pipeline.benchmark_background_rpc_trace import BackgroundRpcTrace, verify_source


class Sink:
    def __init__(self):
        self.rows = []
    def emit(self, kind, **fields):
        self.rows.append({'kind': kind, **fields})


def context():
    return {'frame': 10, 'elapsed_seconds': .5}


def behavior_class():
    class Behavior:
        _tm_port = 8000
        def _remove_actor_info(self, actor):
            actor.log.append('bookkeeping')
        def _destroy_actor(self, actor):
            self._remove_actor_info(actor)
            try:
                actor.set_autopilot(False, self._tm_port)
                actor.destroy()
            except RuntimeError:
                pass
    return Behavior


class Actor:
    id = 42
    type_id = 'vehicle.example'
    def __init__(self, mode='success'):
        self.is_alive = True
        self.log = []
        self.mode = mode
    def set_autopilot(self, enabled, port):
        self.log.append(('autopilot', enabled, port))
        if self.mode == 'autopilot_error':
            raise RuntimeError('autopilot failed')
    def destroy(self):
        self.log.append('destroy')
        if self.mode == 'destroy_error':
            raise RuntimeError('destroy failed')
        if self.mode == 'false':
            return False
        self.is_alive = False
        return True


def test_records_true_and_false_destroy_results_and_preserves_return():
    cls, sink = behavior_class(), Sink()
    tracer = BackgroundRpcTrace(sink, context)
    digest = tracer.install(cls)
    assert len(digest) == 64
    for mode, value in (('success', True), ('false', False)):
        actor = Actor(mode)
        assert cls()._destroy_actor(actor) is None
        result = sink.rows[-1]
        assert result['destroy']['response'] == {'value': value, 'type': 'bool'}
        assert result['autopilot']['response'] == {'value': None, 'type': 'NoneType'}
        assert result['autopilot']['enabled'] is False and result['autopilot']['tm_port'] == 8000
        assert result['autopilot']['context_before']['frame'] == result['destroy']['context_before']['frame'] == 10
        assert result['swallowed_runtime_error'] is None and result['method_error'] is None
        assert actor.log == ['bookkeeping', ('autopilot', False, 8000), 'destroy']
    with pytest.raises(ValueError, match='already instrumented'):
        tracer.install(cls)


@pytest.mark.parametrize('mode,phase', [('autopilot_error', 'autopilot'), ('destroy_error', 'destroy')])
def test_preserves_swallowed_runtime_errors_and_records_phase(mode, phase):
    cls, sink = behavior_class(), Sink()
    BackgroundRpcTrace(sink, context).install(cls)
    actor = Actor(mode)
    assert cls()._destroy_actor(actor) is None
    result = sink.rows[-1]
    assert result['swallowed_runtime_error']['phase'] == phase and result['method_error'] is None
    assert result['destroy']['issued'] is (phase == 'destroy')
    assert actor.is_alive


def test_bookkeeping_failure_still_propagates_before_rpc_calls():
    cls, sink = behavior_class(), Sink()
    def fail(self, actor):
        raise ValueError('bookkeeping failed')
    cls._remove_actor_info = fail
    BackgroundRpcTrace(sink, context).install(cls)
    actor = Actor()
    with pytest.raises(ValueError, match='bookkeeping failed'):
        cls()._destroy_actor(actor)
    assert not actor.log and not sink.rows[-1]['autopilot']['issued']
    assert sink.rows[-1]['method_error']['type'] == 'ValueError'


def test_unrecognized_source_is_rejected_without_replacing_method():
    class Changed:
        def _destroy_actor(self, actor):
            actor.destroy()
    original = Changed._destroy_actor
    with pytest.raises(ValueError, match='differs'):
        BackgroundRpcTrace(Sink(), context).install(Changed)
    assert Changed._destroy_actor is original


def test_trace_failure_does_not_change_actor_execution():
    cls = behavior_class()
    sink = SimpleNamespace(emit=lambda *args, **kwargs: (_ for _ in ()).throw(RuntimeError('trace failed')))
    BackgroundRpcTrace(sink, lambda: None).install(cls)
    actor = Actor()
    assert cls()._destroy_actor(actor) is None
    assert not actor.is_alive and actor.log[-1] == 'destroy'


def test_rejects_unrecognized_wrapper_even_if_source_unwraps():
    import functools
    cls = behavior_class()
    original = cls._destroy_actor
    @functools.wraps(original)
    def unknown_wrapper(self, actor):
        return original(self, actor)
    cls._destroy_actor = unknown_wrapper
    with pytest.raises(ValueError, match='wrapped'):
        BackgroundRpcTrace(Sink(), context).install(cls)
    assert cls._destroy_actor is unknown_wrapper


def test_destroy_callsite_is_recorded_without_changing_execution():
    cls, sink = behavior_class(), Sink()
    BackgroundRpcTrace(sink, context).install(cls)
    def exit_junction(behavior, actor):
        behavior._destroy_actor(actor)
    actor = Actor()
    exit_junction(cls(), actor)
    begin = next(row for row in sink.rows if row['kind'] == 'background_rpc_begin')
    assert begin['caller']['function'] == 'exit_junction'
    assert begin['caller']['file'] == __file__
    assert type(begin['caller']['line']) is int
    assert not actor.is_alive
