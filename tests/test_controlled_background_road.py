from types import SimpleNamespace

import pytest


def test_controlled_road_adapter_runs_only_attached_subset(monkeypatch):
    pytest.importorskip('carla')
    py_trees = pytest.importorskip('py_trees')
    background_module = pytest.importorskip('srunner.scenarios.background_activity')
    from feedback_pipeline import controlled_background_road as controlled
    from feedback_pipeline.controlled_background_road import (ControlledBackgroundRoad,
        capture_background_lifecycle, restore_background_lifecycle)
    monkeypatch.setattr(background_module.CarlaDataProvider, 'get_location', lambda actor: object())
    road = object.__new__(background_module.BackgroundBehavior)
    road._tm = SimpleNamespace(calls=[])
    road._map = SimpleNamespace(get_waypoint=lambda location: SimpleNamespace(lane_width=4.0))
    road._lane_width_threshold = 2.25
    # SimpleNamespace is unhashable, so use an identity-hashable actor proxy.
    traffic = type('Actor', (), {'id': 7})()
    road._actors_speed_perc = {traffic: 50.0}
    road._road_dict = {'lane': SimpleNamespace(actors=[traffic])}
    road._scenario_stopped_actors = []
    road._scenario_stopped_back_actors = []
    road._ego_target_speed = 30.0
    road._scenario_max_speed = 0
    calls = []
    road._update_road_actors = lambda: calls.append('road')
    def set_speed():
        calls.append('speed')
        road._tm.calls.append(12.5)
    road._set_actors_speed = set_speed
    source = ControlledBackgroundRoad()
    source.tick_once()
    assert source.status == py_trees.common.Status.RUNNING and not calls
    with pytest.raises(ValueError, match='overridden'):
        source.attach(road, traffic)
    monkeypatch.setattr(controlled, '_check_background', lambda _: None)
    source.attach(road, traffic)
    snapshot = capture_background_lifecycle(source)
    source.tick_once()
    assert calls == ['road', 'speed']
    assert source.last == {'status': 'RUNNING', 'desired_speed': 12.5, 'road_percentage': 50.0,
                           'lane_actor_counts': {'lane': 1}}
    populated_snapshot = capture_background_lifecycle(source)
    target = ControlledBackgroundRoad()
    target.attach(road, traffic)
    with pytest.raises(ValueError, match='snapshot'):
        restore_background_lifecycle(target, {'schema': 'wrong', 'enabled': True})
    assert target.status == py_trees.common.Status.INVALID
    road._scenario_stopped_actors.append(traffic)
    with pytest.raises(ValueError, match='unstopped'):
        restore_background_lifecycle(target, snapshot)
    assert target.status == py_trees.common.Status.INVALID
    road._scenario_stopped_actors.clear()
    restore_background_lifecycle(target, snapshot)
    target.tick_once()
    assert target.last == source.last
    second = ControlledBackgroundRoad()
    second.attach(road, traffic)
    restore_background_lifecycle(second, populated_snapshot)
    assert second.last == source.last
