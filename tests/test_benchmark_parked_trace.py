from types import SimpleNamespace
import pytest
from feedback_pipeline.benchmark_parked_trace import MAX_ITEMS, ParkedVehicleTrace


class Sink:
    def __init__(self):
        self.rows = []
    def emit(self, kind, **fields):
        self.rows.append({'kind': kind, **fields})


def context():
    return {'frame': 10, 'elapsed_seconds': .5}


def make_route():
    class Route:
        def __init__(self):
            self._parked_ids = []
            self.available_parking_locations = [{'location': [1., 2., 3.], 'rotation': [0., 0., 0.], 'mesh': 'mesh'}]
        def spawn_parked_vehicles(self, ego_vehicle, max_scenario_distance=10):
            self._parked_ids.append(42)
            self.available_parking_locations.pop()
            return 'original result'
    return Route


def test_records_bounded_pre_and_post_observations_and_preserves_return():
    route_cls, sink = make_route(), Sink()
    tracer = ParkedVehicleTrace(sink, context)
    tracer.install(route_cls)
    route = route_cls()
    assert route.spawn_parked_vehicles(SimpleNamespace(id=1), max_scenario_distance=12) == 'original result'
    assert [row['kind'] for row in sink.rows] == ['parked_spawn_begin', 'parked_spawn_end']
    assert sink.rows[0]['request'] == {'ego_actor_id': 1, 'max_scenario_distance': 12}
    assert sink.rows[0]['observation']['available_slots']['count'] == 1
    assert sink.rows[1]['observation']['parked_actor_ids']['items'] == [42]
    assert sink.rows[1]['observation']['available_slots']['count'] == 0
    assert sink.rows[1]['method_error'] is None
    assert sink.rows[0]['call_id'] == sink.rows[1]['call_id']
    with pytest.raises(ValueError, match='already installed'):
        tracer.install(route_cls)


def test_preserves_original_exception():
    class Route:
        _parked_ids = []
        available_parking_locations = []
        def spawn_parked_vehicles(self, ego_vehicle, max_scenario_distance=10):
            raise ValueError('original failure')
    sink = Sink()
    ParkedVehicleTrace(sink, context).install(Route)
    with pytest.raises(ValueError, match='original failure'):
        Route().spawn_parked_vehicles(SimpleNamespace(id=1))
    assert sink.rows[-1]['method_error'] == {'type': 'ValueError', 'message': 'original failure'}


def test_truncation_and_observation_errors_do_not_change_method_behavior():
    route_cls, sink = make_route(), Sink()
    ParkedVehicleTrace(sink, context).install(route_cls)
    route = route_cls()
    route._parked_ids = list(range(MAX_ITEMS + 3))
    route.spawn_parked_vehicles(SimpleNamespace(id=1))
    observed = sink.rows[0]['observation']['parked_actor_ids']
    assert observed['count'] == MAX_ITEMS + 3 and observed['truncated'] and len(observed['items']) == MAX_ITEMS
    route = route_cls()
    route._parked_ids = None
    with pytest.raises(AttributeError):
        route.spawn_parked_vehicles(SimpleNamespace(id=1))
    assert any(row['kind'] == 'trace_error' and row['operation'] == 'parked_snapshot' for row in sink.rows)


def test_failed_sink_or_context_does_not_change_return():
    route_cls = make_route()
    sink = SimpleNamespace(emit=lambda *args, **kwargs: (_ for _ in ()).throw(RuntimeError('trace failed')))
    ParkedVehicleTrace(sink, lambda: None).install(route_cls)
    assert route_cls().spawn_parked_vehicles(SimpleNamespace(id=1)) == 'original result'


def test_works_after_existing_generic_route_worker_wrapper():
    route_cls, sink = make_route(), Sink()
    original = route_cls.spawn_parked_vehicles
    def generic_worker_wrapper(self, *args, **kwargs):
        return original(self, *args, **kwargs)
    route_cls.spawn_parked_vehicles = generic_worker_wrapper
    ParkedVehicleTrace(sink, context).install(route_cls)
    assert route_cls().spawn_parked_vehicles(ego_vehicle=SimpleNamespace(id=11)) == 'original result'
    assert [row['kind'] for row in sink.rows] == ['parked_spawn_begin', 'parked_spawn_end']
    assert sink.rows[0]['request'] == {'ego_actor_id': 11, 'max_scenario_distance': 10}
