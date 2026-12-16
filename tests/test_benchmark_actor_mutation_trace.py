from types import SimpleNamespace

import pytest
from feedback_pipeline.benchmark_actor_mutation_trace import ActorMutationTrace
from scripts.audit_benchmark_event_prefix import audit_actor_mutations


class Trace:
    def __init__(self): self.events = []
    def emit(self, kind, **values): self.events.append({'kind': kind, **values})


class Actor:
    id = 21
    type_id = 'vehicle.test'
    def set_transform(self, value): return 'unchanged'
    def set_location(self, value): return None
    def set_collisions(self, value): return None
    def set_enable_gravity(self, value): return None
    def set_simulate_physics(self, value):
        if not value:
            raise RuntimeError('rpc failed')
    def set_target_angular_velocity(self, value): return None
    def destroy(self): return True


def test_actor_mutation_observer_preserves_calls_failures_and_arguments():
    events = Trace()
    tracer = ActorMutationTrace(events, lambda: {'frame': 12, 'elapsed_seconds': .6})
    originals = {name: getattr(Actor, name) for name in tracer.METHODS}
    tracer.install(Actor)
    actor = Actor()
    transform = SimpleNamespace(location=SimpleNamespace(x=1, y=2, z=3),
                                rotation=SimpleNamespace(pitch=4, yaw=5, roll=6))
    try:
        assert actor.set_transform(transform) == 'unchanged'
        with pytest.raises(RuntimeError, match='rpc failed'):
            actor.set_simulate_physics(False)
        assert actor.set_target_angular_velocity(SimpleNamespace(x=7, y=8, z=9)) is None
        assert actor.set_location(SimpleNamespace(x=1, y=2, z=3)) is None
        assert actor.set_collisions(False) is None
        assert actor.set_enable_gravity(True) is None
        assert actor.destroy() is True
        begins = [e for e in events.events if e['kind'] == 'actor_mutation_begin']
        ends = [e for e in events.events if e['kind'] == 'actor_mutation_end']
        assert [e['call_id'] for e in begins] == [0, 1, 2, 3, 4, 5, 6]
        assert begins[0]['argument'] == {'location': [1, 2, 3], 'rotation': [4, 5, 6]}
        assert begins[1]['argument'] is False
        assert begins[2]['argument'] == [7, 8, 9]
        assert begins[3]['argument'] == [1, 2, 3]
        assert begins[4]['argument'] is False
        assert begins[5]['argument'] is True
        assert begins[6]['argument'] is None
        assert ends[1]['error']['type'] == 'RuntimeError'
        assert ends[2]['returned_none'] is True
        assert ends[6]['returned_bool'] is True
        assert all(e['frame'] == 12 and e['actor_id'] == 21 for e in begins + ends)
        assert all(e['actor_type'] == 'vehicle.test' for e in begins + ends)
    finally:
        tracer.uninstall()
    assert all(getattr(Actor, name) is original for name, original in originals.items())


def test_bad_arguments_are_reported_without_changing_original_call():
    events = Trace()
    tracer = ActorMutationTrace(events, lambda: {'frame': 1, 'elapsed_seconds': 0.05})
    tracer.install(Actor)
    try:
        assert Actor().set_transform('not a transform') == 'unchanged'
        assert events.events[0]['kind'] == 'trace_error'
        assert events.events[1]['argument'] is None
    finally:
        tracer.uninstall()


def test_prefix_reports_calls_crossing_candidate_and_failed_rpc():
    begin = {'kind': 'actor_mutation_begin', 'call_id': 3, 'frame': 9, 'sequence': 1,
             'method': 'set_transform', 'actor_id': 21}
    end = {'kind': 'actor_mutation_end', 'call_id': 3, 'frame': 11, 'sequence': 3,
           'method': 'set_transform', 'actor_id': 21, 'error': {'type': 'RuntimeError'}}
    result = audit_actor_mutations([begin, end], 10)
    assert result['method_counts'] == {'set_transform': 1}
    assert result['crossing_candidate'] == [3]
    assert result['issues'][0]['reason'] == 'call reported an exception'
    with pytest.raises(ValueError, match='duplicate'):
        audit_actor_mutations([begin, begin, end], 10)
