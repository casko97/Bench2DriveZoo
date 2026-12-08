from types import SimpleNamespace

import pytest

from feedback_pipeline.controlled_scenario_parallel import capture_running_parallel, restore_running_parallel
from feedback_pipeline.drive_distance_checkpoint import capture_drive_distance, restore_drive_distance
from feedback_pipeline.scenario_timeout_checkpoint import capture_scenario_timeout, restore_scenario_timeout


def test_restores_running_parallel_and_timeout_termination(monkeypatch):
    carla = pytest.importorskip('carla')
    py_trees = pytest.importorskip('py_trees')
    behaviors = pytest.importorskip('srunner.scenariomanager.scenarioatomics.atomic_behaviors')
    conditions = pytest.importorskip('srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions')
    timer = pytest.importorskip('srunner.scenariomanager.timer')
    monkeypatch.setattr(conditions.CarlaDataProvider, 'get_location', lambda actor: actor.location)
    monkeypatch.setattr(timer.GameTime, '_init', True)
    monkeypatch.setattr(timer.GameTime, '_current_game_time', 10.0)
    board = py_trees.blackboard.Blackboard()
    saved = dict(board.__dict__)
    board.__dict__.clear()
    try:
        def make_tree(actor):
            distance = conditions.DriveDistance(actor, 5.0)
            timeout = behaviors.ScenarioTimeout(3.2, 'parallel_test')
            tree = py_trees.composites.Parallel('controlled', policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ONE)
            tree.add_children([distance, timeout])
            return tree, distance, timeout

        actor = SimpleNamespace(location=carla.Location(x=0))
        source, distance, timeout = make_tree(actor)
        source.tick_once()
        actor.location = carla.Location(x=1)
        timer.GameTime._current_game_time = 11.0
        source.tick_once()
        parallel_state = capture_running_parallel(source)
        distance_state = capture_drive_distance(distance)
        timeout_state = capture_scenario_timeout(timeout, board)
        timer.GameTime._current_game_time = 13.3
        actor.location = carla.Location(x=3)
        source.tick_once()
        expected = (source.status.name, distance.status.name, timeout.status.name, distance._distance,
                    board.get('ScenarioTimeout_parallel_test'), board.get('AC_SwitchActorBlockedTest'))
        assert expected[:3] == ('SUCCESS', 'INVALID', 'SUCCESS')
        assert expected[-2:] == (True, True)

        target_actor = SimpleNamespace(location=carla.Location(x=1))
        target, target_distance, target_timeout = make_tree(target_actor)
        timer.GameTime._current_game_time = 3.0
        restore_drive_distance(target_distance, distance_state, carla.Location)
        restore_scenario_timeout(target_timeout, board, timeout_state)
        restore_running_parallel(target, parallel_state)
        target_actor.location = carla.Location(x=3)
        timer.GameTime._current_game_time = 5.3
        target.tick_once()
        actual = (target.status.name, target_distance.status.name, target_timeout.status.name, target_distance._distance,
                  board.get('ScenarioTimeout_parallel_test'), board.get('AC_SwitchActorBlockedTest'))
        assert actual == expected
        with pytest.raises(ValueError):
            restore_running_parallel(target, parallel_state)
    finally:
        board.__dict__.clear()
        board.__dict__.update(saved)
