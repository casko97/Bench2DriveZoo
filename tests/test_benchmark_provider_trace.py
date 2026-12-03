from types import SimpleNamespace
import pytest
from feedback_pipeline.benchmark_provider_trace import ProviderMutationTrace, MAX_ITEMS


def transform(x):
    return SimpleNamespace(location=SimpleNamespace(x=x, y=2., z=3.),
                           rotation=SimpleNamespace(pitch=0., yaw=10., roll=0.))


def make_provider():
    class Provider:
        _carla_actor_pool = {}

        @staticmethod
        def request_new_actors(actor_list, attribute_filter=None, tick=True):
            return Provider.handle_actor_batch(actor_list, tick)

        @staticmethod
        def request_new_batch_actors(model, amount, spawn_points, autopilot=False, random_location=False,
                                     rolename='scenario', attribute_filter=None, tick=True):
            return Provider.handle_actor_batch(spawn_points, tick)

        @staticmethod
        def handle_actor_batch(batch, tick=True):
            actor = SimpleNamespace(id=42, type_id='vehicle.example')
            Provider._carla_actor_pool[42] = actor
            return [actor]

        @staticmethod
        def remove_actor_by_id(actor_id):
            Provider._carla_actor_pool.pop(actor_id, None)

        @staticmethod
        def remove_actors_in_surrounding(location, distance):
            Provider._carla_actor_pool.clear()
    return Provider


class Sink:
    def __init__(self):
        self.rows = []
    def emit(self, kind, **kwargs):
        self.rows.append({'kind': kind, **kwargs})


def test_nested_provider_batch_and_removal_are_observed_without_changing_results():
    provider, sink = make_provider(), Sink()
    tracer = ProviderMutationTrace(sink, lambda: {'frame': 10, 'elapsed_seconds': .5})
    tracer.install(provider)
    result = provider.request_new_batch_actors('vehicle.*', 1, [transform(1)], autopilot=True, tick=False)
    assert result[0].id == 42
    assert [row['kind'] for row in sink.rows] == ['provider_mutation_begin', 'provider_mutation_begin',
                                                  'provider_mutation_end', 'provider_mutation_end']
    outer, inner = sink.rows[:2]
    assert outer['request']['spawn_points']['items'][0]['rotation'] == [0., 10., 0.]
    assert inner['parent_call_id'] == outer['call_id']
    assert sink.rows[-1]['actors_returned']['items'] == [{'id': 42, 'type': 'vehicle.example'}]
    assert provider.remove_actor_by_id(42) is None
    assert sink.rows[-2]['pool_before']['ids'] == [42] and sink.rows[-1]['pool_after']['ids'] == []


def test_original_exception_propagates_and_is_recorded():
    provider, sink = make_provider(), Sink()
    def fail(actor_id):
        raise ValueError('original failure')
    provider.remove_actor_by_id = staticmethod(fail)
    ProviderMutationTrace(sink, lambda: {'frame': 1, 'elapsed_seconds': 0.}).install(provider)
    with pytest.raises(ValueError, match='original failure'):
        provider.remove_actor_by_id(17)
    assert sink.rows[-1]['error'] == {'type': 'ValueError', 'message': 'original failure'}


def test_trace_failure_does_not_change_provider_behavior():
    provider = make_provider()
    sink = SimpleNamespace(emit=lambda *args, **kwargs: (_ for _ in ()).throw(RuntimeError('trace failed')))
    ProviderMutationTrace(sink, lambda: None).install(provider)
    result = provider.request_new_batch_actors('vehicle.*', 1, [transform(1)])
    assert result[0].id == 42
    assert provider.remove_actor_by_id(42) is None


def test_requests_are_bounded_and_report_truncation():
    provider, sink = make_provider(), Sink()
    ProviderMutationTrace(sink, lambda: {'frame': 1, 'elapsed_seconds': 0.}).install(provider)
    provider.request_new_batch_actors('vehicle.*', MAX_ITEMS + 1, [transform(1)] * (MAX_ITEMS + 1))
    points = sink.rows[0]['request']['spawn_points']
    assert points['count'] == MAX_ITEMS + 1 and len(points['items']) == MAX_ITEMS and points['truncated']
