from types import SimpleNamespace

import pytest

from feedback_pipeline.controlled_scenario_parallel import capture_running_parallel, restore_running_parallel
from feedback_pipeline.controlled_scenario_sequence import (build_scenario_sequence, capture_scenario_sequence,
                                                             restore_scenario_sequence)
from feedback_pipeline.drive_distance_checkpoint import capture_drive_distance, restore_drive_distance
from feedback_pipeline.scenario_timeout_checkpoint import capture_scenario_timeout, restore_scenario_timeout


def test_real_start_and_end_sequences_after_controlled_restore(monkeypatch):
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
        def make(actor):
            distance = conditions.DriveDistance(actor, 5.0)
            timeout = behaviors.ScenarioTimeout(3.2, 'sequence_test')
            parallel = py_trees.composites.Parallel('controlled', policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ONE)
            parallel.add_children([distance, timeout])
            return build_scenario_sequence(parallel, 'route_sequence'), parallel, distance, timeout

        actor = SimpleNamespace(location=carla.Location(x=0))
        source, parallel, distance, timeout = make(actor)
        assert board.get('route_sequence') is False  # Actual trigger constructor initializes the flag.
        board.set('route_sequence', True)
        source.tick_once()
        actor.location = carla.Location(x=1)
        timer.GameTime._current_game_time = 11.0
        source.tick_once()
        sequence_state = capture_scenario_sequence(source, board, 'route_sequence')
        parallel_state = capture_running_parallel(parallel)
        distance_state = capture_drive_distance(distance)
        timeout_state = capture_scenario_timeout(timeout, board)
        actor.location = carla.Location(x=3)
        timer.GameTime._current_game_time = 13.3
        source.tick_once()
        end = source.children[2]
        expected = (source.status.name, source.current_index, parallel.status.name, end.status.name,
                    end.current_index, end.children[0].status.name, end.children[1].status.name,
                    board.get('route_sequence'), board.get('ScenarioTimeout_sequence_test'))
        assert expected == ('RUNNING', 2, 'SUCCESS', 'RUNNING', 1, 'SUCCESS', 'RUNNING', False, True)

        target_actor = SimpleNamespace(location=carla.Location(x=1))
        target, target_parallel, target_distance, target_timeout = make(target_actor)
        timer.GameTime._current_game_time = 3.0
        restore_drive_distance(target_distance, distance_state, carla.Location)
        restore_scenario_timeout(target_timeout, board, timeout_state)
        restore_running_parallel(target_parallel, parallel_state)
        with pytest.raises(ValueError, match='route flag'):
            restore_scenario_sequence(target, board, sequence_state)
        assert target.status.name == 'INVALID' and target.current_index == -1
        board.set('route_sequence', True)
        restore_scenario_sequence(target, board, sequence_state)
        target_actor.location = carla.Location(x=3)
        timer.GameTime._current_game_time = 5.3
        target.tick_once()
        target_end = target.children[2]
        actual = (target.status.name, target.current_index, target_parallel.status.name, target_end.status.name,
                  target_end.current_index, target_end.children[0].status.name, target_end.children[1].status.name,
                  board.get('route_sequence'), board.get('ScenarioTimeout_sequence_test'))
        assert actual == expected
        target.tick_once()
        assert target.status.name == 'RUNNING' and target_end.current_index == 1
    finally:
        board.__dict__.clear()
        board.__dict__.update(saved)
