from types import SimpleNamespace

import pytest

pytest.importorskip('carla')
py_trees = pytest.importorskip('py_trees')
background = pytest.importorskip('srunner.scenarios.background_activity')
from feedback_pipeline import controlled_lifecycle_road as controlled


class Actor:
    def __init__(self, ident):
        self.id = ident


def make_road(actors):
    road = object.__new__(background.BackgroundBehavior)
    road._tm = SimpleNamespace(calls=[])
    road._map = SimpleNamespace(get_waypoint=lambda _: SimpleNamespace(lane_width=4.0))
    road._lane_width_threshold = 2.25
    road._road_dict = {'lane': SimpleNamespace(actors=list(actors))}
    road._scenario_stopped_actors = []
    road._scenario_stopped_back_actors = []
    road._actors_speed_perc = {actor: 50.0 for actor in actors}
    road._ego_target_speed, road._scenario_max_speed = 30.0, 0
    road._update_road_actors = lambda: None
    road._set_actors_speed = lambda: road._tm.calls.extend((actor.id, 12.5) for actor in road._actors_speed_perc)
    return road


def test_controlled_lifecycle_transitions_and_remapped_restore(monkeypatch):
    monkeypatch.setattr(controlled, '_check_background', lambda _: None)
    monkeypatch.setattr(controlled.CarlaDataProvider, 'get_location', lambda _: object())
    first, second = Actor(1), Actor(2)
    road = make_road([first])
    node = controlled.ControlledLifecycleRoad()
    node.tick_once()  # Inert until the harness has refreshed the provider.
    node.attach(road, {'first': first})
    node.tick_once()
    assert node.last['requests'][0]['label'] == 'first'
    road._road_dict['lane'].actors.append(second)
    road._actors_speed_perc[second] = 50.0
    with pytest.raises(ValueError, match='membership'):
        node.tick_once()  # Unannounced mutations are rejected.
    node.replace_actors({'first': first, 'second': second})
    node.tick_once()
    assert [row['label'] for row in node.last['requests']] == ['first', 'second']
    road._road_dict['lane'].actors.remove(first)
    del road._actors_speed_perc[first]
    node.replace_actors({'second': second})
    node.tick_once()
    snapshot = controlled.capture_lifecycle_road(node)
    mapped = Actor(42)
    target = controlled.ControlledLifecycleRoad()
    target.attach(make_road([mapped]), {'second': mapped})
    with pytest.raises(ValueError, match='snapshot'):
        controlled.restore_lifecycle_road(target, dict(snapshot, labels=['first']))
    assert target.status == py_trees.common.Status.INVALID
    controlled.restore_lifecycle_road(target, snapshot)
    target.tick_once()
    assert target.last == node.last


def test_lifecycle_rejects_bad_actor_sets_and_unexpected_calls(monkeypatch):
    monkeypatch.setattr(controlled, '_check_background', lambda _: None)
    monkeypatch.setattr(controlled.CarlaDataProvider, 'get_location', lambda _: object())
    a, b = Actor(1), Actor(2)
    road = make_road([a])
    node = controlled.ControlledLifecycleRoad()
    with pytest.raises(ValueError):
        node.attach(road, {'a': a, 'alias': a})
    node.attach(road, {'a': a})
    node.tick_once()
    with pytest.raises(ValueError, match='membership'):
        node.replace_actors({'b': b})
    assert node.actors == {'a': a}
    road._set_actors_speed = lambda: road._tm.calls.append((999, 12.5))
    with pytest.raises(RuntimeError, match='requests'):
        node.tick_once()
    road._scenario_stopped_actors.append(a)
    with pytest.raises(ValueError, match='unstopped'):
        controlled.capture_lifecycle_road(node)


def test_new_actor_without_provider_location_and_narrow_lanes(monkeypatch):
    monkeypatch.setattr(controlled, '_check_background', lambda _: None)
    actor = Actor(1)
    road = make_road([actor])
    node = controlled.ControlledLifecycleRoad()
    node.attach(road, {'traffic': actor})
    monkeypatch.setattr(controlled.CarlaDataProvider, 'get_location', lambda _: None)
    node.tick_once()
    assert node.last['requests'][0]['label'] == 'traffic'
    monkeypatch.setattr(controlled.CarlaDataProvider, 'get_location', lambda _: object())
    road._map.get_waypoint = lambda _: SimpleNamespace(lane_width=1.0)
    with pytest.raises(RuntimeError, match='ordinary-width'):
        node.tick_once()
