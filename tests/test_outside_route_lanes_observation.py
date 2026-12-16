from types import SimpleNamespace

import pytest
from feedback_pipeline.scenario_tree_state_observation import _observe_benchmark_partial, lane_route_digest


def test_route_digest_changes_with_geometry_and_rejects_nonfinite():
    def transform(x):
        return SimpleNamespace(location=SimpleNamespace(x=x, y=0, z=0),
                               rotation=SimpleNamespace(pitch=0, yaw=0, roll=0))
    assert lane_route_digest([transform(0), transform(1)]) != lane_route_digest([transform(1), transform(0)])
    with pytest.raises(ValueError, match='invalid'):
        lane_route_digest([transform(float('nan'))])


def test_observes_lane_criterion_state_and_existing_event():
    point = SimpleNamespace(road_id=1, section_id=0, lane_id=-1, s=12.5,
        transform=SimpleNamespace(location=SimpleNamespace(x=1, y=2, z=3),
                                  rotation=SimpleNamespace(pitch=0, yaw=90, roll=0)))
    event = SimpleNamespace(get_type=lambda: SimpleNamespace(name='OUTSIDE_ROUTE_LANES_INFRACTION'),
                            get_frame=lambda: 23, get_message=lambda: 'outside',
                            get_dict=lambda: {'distance': 2.5, 'percentage': 25.0})
    node = SimpleNamespace(actor=SimpleNamespace(id=9), _current_index=2, _route_length=10,
        _route_transforms=[point.transform] * 10,
        _total_distance=10., _wrong_distance=2.5, events=[event], test_status='FAILURE',
        _last_road_id=1, _last_lane_id=-1, _traffic_event=event, _last_ego_waypoint=point,
        _outside_lane_active=True, _wrong_lane_active=False, _wrong_direction_active=True, actual_value=25.)
    board = SimpleNamespace(AC_SwitchWrongDirectionTest=None)
    state = _observe_benchmark_partial(node, 'outside_route_lanes', board)
    assert state['actor_id'] == 9 and state['wrong_distance'] == 2.5
    assert state['last_ego_waypoint']['lane_id'] == -1
    assert len(state['route_transform_sha256']) == 64
    assert state['traffic_event']['frame'] == 23
    assert state['wrong_direction_switch'] == {'present': True, 'value': None}
    node._wrong_distance = 11
    with pytest.raises(ValueError, match='unsupported lane criterion'):
        _observe_benchmark_partial(node, 'outside_route_lanes', board)
    node._wrong_distance = 2.5
    node.events = []
    with pytest.raises(ValueError, match='unsupported lane infraction'):
        _observe_benchmark_partial(node, 'outside_route_lanes', board)


def test_observer_with_benchmark_criterion_when_dependencies_available(monkeypatch):
    carla = pytest.importorskip('carla')
    provider_module = pytest.importorskip('srunner.scenariomanager.carla_data_provider')
    criteria = pytest.importorskip('srunner.scenariomanager.scenarioatomics.atomic_criteria')
    from feedback_pipeline.scenario_tree_state_observation import observe_node_state
    point = SimpleNamespace(road_id=1, section_id=0, lane_id=-1, s=5., transform=carla.Transform())
    monkeypatch.setattr(provider_module.CarlaDataProvider, 'get_map',
                        staticmethod(lambda: SimpleNamespace(get_waypoint=lambda loc: point)))
    actor = SimpleNamespace(id=9, get_location=lambda: carla.Location())
    node = criteria.OutsideRouteLanesTest(actor, [(carla.Transform(), None)])
    kind = 'srunner.scenariomanager.scenarioatomics.atomic_criteria.OutsideRouteLanesTest'
    initial = observe_node_state(node, kind)
    assert initial['status'] == 'partial' and initial['state']['traffic_event'] is None
    node._total_distance, node._wrong_distance = 10., 2.
    node._set_traffic_event()
    observed = observe_node_state(node, kind)
    assert observed['status'] == 'partial'
    assert observed['state']['traffic_event']['details'] == {'distance': 2., 'percentage': 20.}
    assert observed['state']['route_transform_sha256'] == initial['state']['route_transform_sha256']
