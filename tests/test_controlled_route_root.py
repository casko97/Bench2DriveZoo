from types import SimpleNamespace

import pytest

from feedback_pipeline.controlled_route_root import (build_controlled_route_root, capture_controlled_route_root,
                                                       restore_controlled_route_root)
from feedback_pipeline.controlled_scenario_parallel import capture_running_parallel, restore_running_parallel
from feedback_pipeline.controlled_scenario_sequence import (build_scenario_sequence, capture_scenario_sequence,
                                                               restore_scenario_sequence)
from feedback_pipeline.drive_distance_checkpoint import capture_drive_distance, restore_drive_distance
from feedback_pipeline.running_scenario_triggerer import capture_running_triggerer, restore_running_triggerer
from feedback_pipeline.scenario_timeout_checkpoint import capture_scenario_timeout, restore_scenario_timeout
from feedback_pipeline.scenario_timeout_criterion import capture_timeout_criterion, restore_timeout_criterion


@pytest.mark.parametrize('with_background', [False, True, 'lifecycle'])
def test_triggerer_scenario_and_criterion_run_under_restored_root(monkeypatch, with_background):
    carla = pytest.importorskip('carla')
    py_trees = pytest.importorskip('py_trees')
    pytest.importorskip('leaderboard.scenarios.route_scenario')
    behavior = pytest.importorskip('srunner.scenariomanager.scenarioatomics.atomic_behaviors')
    conditions = pytest.importorskip('srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions')
    criteria = pytest.importorskip('srunner.scenariomanager.scenarioatomics.atomic_criteria')
    timer = pytest.importorskip('srunner.scenariomanager.timer')
    from feedback_pipeline import controlled_background_road as controlled_road
    from feedback_pipeline import controlled_lifecycle_road as lifecycle_road
    monkeypatch.setattr(behavior.CarlaDataProvider, 'get_world', lambda: None)
    monkeypatch.setattr(behavior.CarlaDataProvider, 'get_map', lambda: None)
    monkeypatch.setattr(behavior.CarlaDataProvider, 'get_location', lambda actor: actor.location)
    monkeypatch.setattr(timer.GameTime, '_init', True)
    monkeypatch.setattr(timer.GameTime, '_current_game_time', 10.0)
    monkeypatch.setattr(timer.GameTime, '_last_frame', 100)
    board = py_trees.blackboard.Blackboard()
    saved = dict(board.__dict__)
    board.__dict__.clear()
    try:
        if with_background:
            monkeypatch.setattr(controlled_road, '_check_background', lambda _: None)
            monkeypatch.setattr(lifecycle_road, '_check_background', lambda _: None)

        def fake_road(actor_id):
            traffic = type('Actor', (), {'id': actor_id, 'location': carla.Location(x=5)})()
            sink = SimpleNamespace(calls=[])
            road = SimpleNamespace(_tm=sink, _map=SimpleNamespace(
                get_waypoint=lambda location: SimpleNamespace(lane_width=4.0)), _lane_width_threshold=2.25,
                _actors_speed_perc={traffic: 50.0}, _road_dict={'lane': SimpleNamespace(actors=[traffic])},
                _scenario_stopped_actors=[], _scenario_stopped_back_actors=[],
                _ego_target_speed=30.0, _scenario_max_speed=0)
            road._update_road_actors = lambda: None
            road._set_actors_speed = lambda: sink.calls.extend(
                [(actor.id, 12.5) for actor in road._actors_speed_perc] if with_background == 'lifecycle' else [12.5])
            return road, traffic

        def make_background():
            if with_background == 'lifecycle':
                return lifecycle_road.ControlledLifecycleRoad()
            return controlled_road.ControlledBackgroundRoad() if with_background else None

        def attach_background(node, ident):
            road, traffic = fake_road(ident)
            node.attach(road, {'traffic': traffic} if with_background == 'lifecycle' else traffic)

        route = [(SimpleNamespace(location=carla.Location(x=x)), None) for x in range(10)]
        def pieces(actor):
            triggerer = behavior.ScenarioTriggerer(actor, route, [('controlled_route', carla.Location(x=0))], 1.5)
            distance = conditions.DriveDistance(actor, 5)
            timeout = behavior.ScenarioTimeout(3.2, 'root_test')
            parallel = py_trees.composites.Parallel('behavior', policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ONE)
            parallel.add_children([distance, timeout])
            sequence = build_scenario_sequence(parallel, 'controlled_route')
            criterion = criteria.ScenarioTimeoutTest(actor, 'root_test')
            return triggerer, distance, timeout, parallel, sequence, criterion

        actor = SimpleNamespace(id=1, location=carla.Location(x=0))
        triggerer, distance, timeout, parallel, sequence, criterion = pieces(actor)
        background = make_background()
        root = build_controlled_route_root(triggerer, sequence, criterion, 'controlled_route', background)
        assert board.get('controlled_route') is False
        root.tick_once()
        assert board.get('controlled_route') is True
        actor.location = carla.Location(x=1)
        timer.GameTime._current_game_time = 11.0
        timer.GameTime._last_frame = 101
        root.tick_once()
        if background is not None:
            attach_background(background, 3)
            if with_background == 'lifecycle':
                road = background.background
                first = background.actors['traffic']
                second = type('Actor', (), {'id': 5, 'location': carla.Location(x=6)})()
                road._road_dict['lane'].actors.append(second)
                road._actors_speed_perc[second] = 50.0
                background.replace_actors({'traffic': first, 'new': second})
                root.tick_once()
                assert [item['label'] for item in background.last['requests']] == ['traffic', 'new']
                road._road_dict['lane'].actors.remove(first)
                del road._actors_speed_perc[first]
                background.replace_actors({'traffic': second})
                root.tick_once()
            background_state = (lifecycle_road.capture_lifecycle_road(background) if with_background == 'lifecycle'
                                else controlled_road.capture_background_lifecycle(background))
        trigger_state = capture_running_triggerer(triggerer, board)
        distance_state = capture_drive_distance(distance)
        timeout_state = capture_scenario_timeout(timeout, board)
        parallel_state = capture_running_parallel(parallel)
        sequence_state = capture_scenario_sequence(sequence, board, 'controlled_route')
        criterion_state = capture_timeout_criterion(root.children[1].children[1], board, 'controlled_route')
        root_state = capture_controlled_route_root(root, board, 'controlled_route')
        timer.GameTime._current_game_time = 13.3
        timer.GameTime._last_frame = 123
        actor.location = carla.Location(x=3)
        root.tick_once()
        assert root.status.name == 'RUNNING' and board.get('controlled_route') is False
        assert len(criterion.events) == 1 and criterion.events[0].get_type().name == 'SCENARIO_TIMEOUT'
        assert root.children[1].current_index == 2 and root.children[1].children[2].status.name == 'RUNNING'
        root.tick_once()
        assert board.get('controlled_route') is False  # Already-triggered scenario is not started again.

        target_actor = SimpleNamespace(id=2, location=carla.Location(x=1))
        target_triggerer, target_distance, target_timeout, target_parallel, target_sequence, target_criterion = pieces(target_actor)
        target_background = make_background()
        if target_background is not None:
            attach_background(target_background, 4)
            if with_background == 'lifecycle':
                lifecycle_road.restore_lifecycle_road(target_background, background_state)
            else:
                controlled_road.restore_background_lifecycle(target_background, background_state)
        target_root = build_controlled_route_root(target_triggerer, target_sequence, target_criterion,
                                                  'controlled_route', target_background)
        timer.GameTime._current_game_time = 3.0
        restore_running_triggerer(target_triggerer, board, trigger_state)
        restore_drive_distance(target_distance, distance_state, carla.Location)
        restore_scenario_timeout(target_timeout, board, timeout_state)
        restore_running_parallel(target_parallel, parallel_state)
        restore_timeout_criterion(target_root.children[1].children[1], board, criterion_state)
        restore_scenario_sequence(target_sequence, board, sequence_state)
        with pytest.raises(ValueError, match='invalid route root snapshot'):
            restore_controlled_route_root(target_root, board, {**root_state, 'criteria_index': 2})
        assert target_root.status.name == 'INVALID' and target_root.children[1].current_index == -1
        target_idle = target_root.children[1].children[2]
        target_idle._duration = 1.0
        with pytest.raises(ValueError, match='criteria wrapper'):
            restore_controlled_route_root(target_root, board, root_state)
        target_idle._duration = float('inf')
        restore_controlled_route_root(target_root, board, root_state)
        timer.GameTime._current_game_time = 5.3
        timer.GameTime._last_frame = 623
        target_actor.location = carla.Location(x=3)
        target_root.tick_once()
        assert target_root.status.name == 'RUNNING' and board.get('controlled_route') is False
        assert len(target_criterion.events) == 1 and target_criterion.events[0].get_type().name == 'SCENARIO_TIMEOUT'
        assert target_criterion.events[0].get_frame() - 600 == criterion.events[0].get_frame() - 100
        assert target_root.children[1].current_index == 2 and target_root.children[1].children[2].status.name == 'RUNNING'
        if target_background is not None:
            assert target_background.last == background.last
        target_root.tick_once()
        assert board.get('controlled_route') is False
    finally:
        board.__dict__.clear()
        board.__dict__.update(saved)
