from types import SimpleNamespace

import pytest

from feedback_pipeline.running_scenario_triggerer import (capture_running_triggerer, restore_running_triggerer,
                                                            validate_triggerer_environment)


def test_running_triggerer_starts_scenario_and_does_not_restart_it(monkeypatch):
    pytest.importorskip('carla')
    py_trees = pytest.importorskip('py_trees')
    module = pytest.importorskip('srunner.scenariomanager.scenarioatomics.atomic_behaviors')
    provider = module.CarlaDataProvider
    monkeypatch.setattr(provider, 'get_world', lambda: None)
    monkeypatch.setattr(provider, 'get_map', lambda: None)
    monkeypatch.setattr(provider, 'get_location', lambda actor: actor.location)

    class Loc:
        def __init__(self, x):
            self.x, self.y, self.z = float(x), 0.0, 0.0
        def distance(self, other):
            return abs(self.x - other.x)

    board = py_trees.blackboard.Blackboard()
    saved = dict(board.__dict__)
    board.__dict__.clear()
    try:
        route = [(SimpleNamespace(location=Loc(x)), None) for x in range(5)]
        registry = [('linked_scenario', Loc(0)), ('later', Loc(4))]
        board.set('linked_scenario', False)
        board.set('later', False)
        source = module.ScenarioTriggerer(SimpleNamespace(id=1, location=Loc(0)), route, list(registry), 1.5)
        validate_triggerer_environment(source, board)
        with pytest.raises(ValueError, match='must be running'):
            capture_running_triggerer(source, board)
        source.tick_once()
        assert board.get('linked_scenario') is True
        snapshot = capture_running_triggerer(source, board)
        target = module.ScenarioTriggerer(SimpleNamespace(id=2, location=Loc(0)), route, list(registry), 1.5)
        board.set('running_WF_actor_2', 42)
        with pytest.raises(ValueError, match='waypoint-follower'):
            restore_running_triggerer(target, board, snapshot)
        assert target.status == py_trees.common.Status.INVALID
        board.__dict__.pop('running_WF_actor_2')
        restore_running_triggerer(target, board, snapshot)
        assert target.status == py_trees.common.Status.RUNNING
        board.set('linked_scenario', False)  # Scenario end behavior clears it.
        source.tick_once()
        assert board.get('linked_scenario') is False
        target.tick_once()
        assert board.get('linked_scenario') is False
        assert capture_running_triggerer(source, board) == capture_running_triggerer(target, board)
        board.set('running_WF_actor_1', 42)
        with pytest.raises(ValueError, match='waypoint-follower'):
            capture_running_triggerer(source, board)
    finally:
        board.__dict__.clear()
        board.__dict__.update(saved)
