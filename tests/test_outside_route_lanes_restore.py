import copy
from types import SimpleNamespace

import pytest
from feedback_pipeline.outside_route_lanes_restore import restore_fresh_event_lane_criterion
from feedback_pipeline.scenario_tree_state_observation import observe_node_state


def test_restored_benchmark_lane_criterion_advances_like_source(monkeypatch):
    carla = pytest.importorskip('carla')
    py_trees = pytest.importorskip('py_trees')
    provider = pytest.importorskip('srunner.scenariomanager.carla_data_provider').CarlaDataProvider
    criteria = pytest.importorskip('srunner.scenariomanager.scenarioatomics.atomic_criteria')
    point = SimpleNamespace(road_id=1, section_id=0, lane_id=-1, s=22., lane_width=3.5, is_junction=False,
                            transform=carla.Transform(carla.Location(x=22)))
    def get_waypoint(location, **kwargs):
        return None if kwargs.get('lane_type') == carla.LaneType.Parking else point
    world_map = SimpleNamespace(get_waypoint=get_waypoint, get_waypoint_xodr=lambda *args: point)
    monkeypatch.setattr(provider, 'get_map', staticmethod(lambda: world_map))
    monkeypatch.setattr(provider, 'get_location', staticmethod(lambda actor: actor.get_location()))
    ego = {'location': carla.Location(x=22)}
    actor = lambda ident: SimpleNamespace(id=ident, get_location=lambda: ego['location'],
                                          get_transform=lambda: carla.Transform(ego['location']))
    route = [(carla.Transform(carla.Location(x=x)), None) for x in (0, 10, 20, 30)]
    source = criteria.OutsideRouteLanesTest(actor(9), route)
    target = criteria.OutsideRouteLanesTest(actor(19), route)
    source._current_index, source._total_distance = 1, 10.
    source._last_road_id, source._last_lane_id = 1, -1
    board = py_trees.blackboard.Blackboard()
    board.set('AC_SwitchWrongDirectionTest', None, overwrite=True)
    kind = 'srunner.scenariomanager.scenarioatomics.atomic_criteria.OutsideRouteLanesTest'
    state = observe_node_state(source, kind)['state']
    result = restore_fresh_event_lane_criterion(target, state, source_path=criteria.__file__,
        actor_mapping={9: 19}, board=board, location_factory=carla.Location)
    assert result['training_ready'] is False
    assert target._current_index == 1 and target._total_distance == 10.
    source.update()
    target.update()
    left, right = observe_node_state(source, kind)['state'], observe_node_state(target, kind)['state']
    left.pop('actor_id')
    right.pop('actor_id')
    assert left == right
    assert left['route_index'] == 2 and left['total_distance'] == 20.

    # Continue beyond the next route point, outside the driving lane. Both
    # criteria should create the same actual Bench2Drive infraction event.
    ego['location'] = carla.Location(x=32, y=3)
    point.transform.location = carla.Location(x=32)
    source.update()
    target.update()
    left, right = observe_node_state(source, kind)['state'], observe_node_state(target, kind)['state']
    left.pop('actor_id')
    right.pop('actor_id')
    assert left == right
    assert left['route_index'] == 3 and left['total_distance'] == 30.
    assert left['wrong_distance'] == 10.
    assert len(source.events) == len(target.events) == 1
    assert source.events[0].get_type() == criteria.TrafficEventType.OUTSIDE_ROUTE_LANES_INFRACTION
    assert source.events[0].get_dict() == target.events[0].get_dict()


def test_restore_rejects_mismatched_route_before_mutating(monkeypatch):
    carla = pytest.importorskip('carla')
    py_trees = pytest.importorskip('py_trees')
    provider = pytest.importorskip('srunner.scenariomanager.carla_data_provider').CarlaDataProvider
    criteria = pytest.importorskip('srunner.scenariomanager.scenarioatomics.atomic_criteria')
    point = SimpleNamespace(road_id=1, section_id=0, lane_id=-1, s=0., transform=carla.Transform())
    monkeypatch.setattr(provider, 'get_map', staticmethod(lambda: SimpleNamespace(get_waypoint=lambda loc: point)))
    actor = SimpleNamespace(id=9, get_location=lambda: carla.Location())
    node = criteria.OutsideRouteLanesTest(actor, [(carla.Transform(), None)])
    from feedback_pipeline.scenario_tree_state_observation import observe_node_state
    state = observe_node_state(node, 'srunner.scenariomanager.scenarioatomics.atomic_criteria.OutsideRouteLanesTest')['state']
    original = copy.deepcopy(state)
    state['route_transform_sha256'] = '0' * 64
    with pytest.raises(ValueError, match='route differs'):
        restore_fresh_event_lane_criterion(node, state, source_path=criteria.__file__, actor_mapping={9: 9},
                                          board=py_trees.blackboard.Blackboard(), location_factory=carla.Location)
    assert node._current_index == 0 and node._total_distance == 0 and node.test_status == 'INIT'
    original['traffic_event'] = {'frame': 1}
    original['event_count'] = 1
    with pytest.raises(ValueError, match='prior lane infraction'):
        restore_fresh_event_lane_criterion(node, original, source_path=criteria.__file__, actor_mapping={9: 9},
                                          board=py_trees.blackboard.Blackboard(), location_factory=carla.Location)
    assert not node.events and node._traffic_event is None and node._current_index == 0
