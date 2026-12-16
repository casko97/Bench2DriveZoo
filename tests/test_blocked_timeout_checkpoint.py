from types import SimpleNamespace

import pytest

from feedback_pipeline.blocked_timeout_checkpoint import capture_blocked_timeout, restore_blocked_timeout
from feedback_pipeline.scenario_timeout_checkpoint import capture_scenario_timeout


@pytest.fixture
def environment(monkeypatch):
    carla = pytest.importorskip('carla')
    py_trees = pytest.importorskip('py_trees')
    behaviors = pytest.importorskip('srunner.scenariomanager.scenarioatomics.atomic_behaviors')
    criteria = pytest.importorskip('srunner.scenariomanager.scenarioatomics.atomic_criteria')
    timer = pytest.importorskip('srunner.scenariomanager.timer')
    board = py_trees.blackboard.Blackboard()
    saved = dict(board.__dict__)
    board.__dict__.clear()
    monkeypatch.setattr(timer.GameTime, '_init', True)
    monkeypatch.setattr(timer.GameTime, '_current_game_time', 10.0)
    monkeypatch.setattr(criteria.CarlaDataProvider, 'get_velocity', lambda actor: actor.speed)
    monkeypatch.setattr(criteria.CarlaDataProvider, 'get_location', lambda actor: actor.location)
    yield carla, py_trees, behaviors, criteria, timer.GameTime, board
    board.__dict__.clear()
    board.__dict__.update(saved)


def test_consumed_switch_and_blocked_timer_replay_together(environment):
    carla, py_trees, behaviors, criteria, clock, board = environment
    actor = SimpleNamespace(speed=2.0, location=carla.Location(x=1, y=2, z=3))
    timeout = behaviors.ScenarioTimeout(3.0, 'shared')
    blocked = criteria.ActorBlockedTest(actor, min_speed=1.0, max_time=1.0)
    timeout.tick_once()
    blocked.tick_once()
    assert board.get('AC_SwitchActorBlockedTest') is None
    assert blocked._active is False
    clock._current_game_time = 11.0
    snapshot = capture_blocked_timeout(timeout, blocked, board)
    with pytest.raises(ValueError, match='present Boolean'):
        capture_scenario_timeout(timeout, board)

    def continuation(t, b, offset):
        rows = []
        actor.speed = 0.0
        for elapsed in (1.0, 2.1, 2.5, 3.2, 3.3):
            clock._current_game_time = offset + elapsed
            if t.status == py_trees.common.Status.RUNNING:
                t.tick_once()
            b.tick_once()
            rows.append((t.status.name, b.status.name, b._active, b.test_status,
                         board.get('AC_SwitchActorBlockedTest'),
                         board.get('ScenarioTimeout_shared'), len(b.events)))
        return rows

    expected = continuation(timeout, blocked, 11.0)
    assert expected[0][2] is False and expected[1][2] is True
    assert expected[-1][3] == 'FAILURE' and expected[-1][-1] == 2
    target_timeout = behaviors.ScenarioTimeout(3.0, 'shared')
    target_blocked = criteria.ActorBlockedTest(actor, min_speed=1.0, max_time=1.0)
    clock._current_game_time = 30.0
    restore_blocked_timeout(target_timeout, target_blocked, board, snapshot)
    actual = continuation(target_timeout, target_blocked, 30.0)
    assert actual == expected


def test_observer_records_consumed_timeout_as_partial(environment):
    from feedback_pipeline.scenario_tree_state_observation import observe_node_state
    carla, _, behaviors, criteria, _, board = environment
    actor = SimpleNamespace(speed=2.0, location=carla.Location(x=1, y=2, z=3))
    timeout = behaviors.ScenarioTimeout(3.0, 'shared')
    blocked = criteria.ActorBlockedTest(actor, min_speed=1.0, max_time=1.0)
    timeout.tick_once()
    blocked.tick_once()
    before = dict(board.__dict__)
    observed = observe_node_state(timeout, 'srunner.scenariomanager.scenarioatomics.atomic_behaviors.ScenarioTimeout')
    assert observed['status'] == 'partial'
    assert observed['state']['blackboard']['AC_SwitchActorBlockedTest'] == {'present': True, 'value': None}
    assert board.__dict__ == before


def test_observer_records_invalid_nodes_without_assuming_they_are_fresh(environment):
    from srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions import DriveDistance
    from feedback_pipeline.scenario_tree_state_observation import observe_node_state
    carla, py_trees, behaviors, _, _, board = environment
    actor = SimpleNamespace(id=42)
    distance = DriveDistance(actor, 10.0)
    distance._distance = 2.0
    distance._location = carla.Location(x=1, y=2, z=3)
    timeout = behaviors.ScenarioTimeout(5.0, 'shared')
    timeout._start_time = 3.0
    before = dict(board.__dict__)
    d = observe_node_state(distance, 'srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions.DriveDistance')
    t = observe_node_state(timeout, 'srunner.scenariomanager.scenarioatomics.atomic_behaviors.ScenarioTimeout')
    assert d['status'] == t['status'] == 'partial'
    assert d['state']['accumulated_distance'] == 2.0 and d['state']['previous_location'] == [1, 2, 3]
    assert d['state']['actor_id'] == 42 and t['state']['start_time'] == 3.0
    assert distance.status == timeout.status == py_trees.common.Status.INVALID
    assert board.__dict__ == before


def test_observer_records_running_blocked_test_with_inactive_timeout(environment):
    from feedback_pipeline.scenario_tree_state_observation import observe_node_state
    carla, _, _, criteria, clock, board = environment
    actor = SimpleNamespace(id=42, speed=2.0, location=carla.Location(x=1, y=2, z=3))
    blocked = criteria.ActorBlockedTest(actor, min_speed=1.0, max_time=10.0)
    blocked.tick_once()
    before = dict(board.__dict__)
    clock._current_game_time = 11.0
    result = observe_node_state(blocked, 'srunner.scenariomanager.scenarioatomics.atomic_criteria.ActorBlockedTest')
    assert result['status'] == 'partial'
    assert result['state']['actor_id'] == 42 and result['state']['active'] is True
    assert result['state']['last_valid_time'] == {'kind': 'elapsed', 'seconds': 1.0}
    assert result['state']['blocked_test_switch'] == {'present': False, 'value': None}
    assert board.__dict__ == before
    blocked._time_last_valid_state = 20.0
    assert observe_node_state(blocked, 'srunner.scenariomanager.scenarioatomics.atomic_criteria.ActorBlockedTest')['status'] == 'error'


def test_rejects_bad_target_before_mutating_timeout_or_board(environment):
    _, py_trees, behaviors, criteria, clock, board = environment
    actor = SimpleNamespace(speed=2.0)
    timeout = behaviors.ScenarioTimeout(3, 'shared')
    blocked = criteria.ActorBlockedTest(actor, 1, 1)
    timeout.tick_once()
    blocked.tick_once()
    clock._current_game_time = 11.0
    snapshot = capture_blocked_timeout(timeout, blocked, board)
    target = behaviors.ScenarioTimeout(3, 'shared')
    wrong = criteria.ActorBlockedTest(actor, 1, 2)
    before = dict(board.__dict__)
    with pytest.raises(ValueError, match='incompatible'):
        restore_blocked_timeout(target, wrong, board, snapshot)
    assert target.status == py_trees.common.Status.INVALID and board.__dict__ == before
    clock._current_game_time = 0.1
    right = criteria.ActorBlockedTest(actor, 1, 1)
    with pytest.raises(ValueError, match='truthiness'):
        restore_blocked_timeout(target, right, board, snapshot)
    assert target.status == py_trees.common.Status.INVALID and board.__dict__ == before


def test_coupled_capture_rejects_pending_switch_and_prior_events(environment):
    _, _, behaviors, criteria, _, board = environment
    actor = SimpleNamespace(speed=2.0)
    timeout = behaviors.ScenarioTimeout(3, 'shared')
    blocked = criteria.ActorBlockedTest(actor, 1, 1)
    timeout.tick_once()
    blocked.tick_once()
    board.set('AC_SwitchActorBlockedTest', True, overwrite=True)
    with pytest.raises(ValueError, match='consumed'):
        capture_blocked_timeout(timeout, blocked, board)
    board.set('AC_SwitchActorBlockedTest', None, overwrite=True)
    blocked.events.append(object())
    with pytest.raises(ValueError, match='prior events'):
        capture_blocked_timeout(timeout, blocked, board)


def test_active_blocked_timer_is_rebased_before_timeout(environment):
    carla, py_trees, behaviors, criteria, clock, board = environment
    actor = SimpleNamespace(speed=0.0, location=carla.Location(x=1))
    timeout = behaviors.ScenarioTimeout(10, 'shared')
    blocked = criteria.ActorBlockedTest(actor, 1, 1)
    timeout.tick_once()
    blocked.tick_once()
    board.set('AC_SwitchActorBlockedTest', True, overwrite=True)
    blocked.tick_once()
    clock._current_game_time = 10.4
    snapshot = capture_blocked_timeout(timeout, blocked, board)
    clock._current_game_time = 11.1
    blocked.tick_once()
    expected = (blocked.test_status, len(blocked.events))
    assert expected == ('FAILURE', 1)
    target_timeout = behaviors.ScenarioTimeout(10, 'shared')
    target_blocked = criteria.ActorBlockedTest(actor, 1, 1)
    clock._current_game_time = 30
    restore_blocked_timeout(target_timeout, target_blocked, board, snapshot)
    clock._current_game_time = 30.7
    target_blocked.tick_once()
    assert (target_blocked.test_status, len(target_blocked.events)) == expected
    assert target_blocked.status == py_trees.common.Status.RUNNING
