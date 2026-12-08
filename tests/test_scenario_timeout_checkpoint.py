import pytest

from feedback_pipeline.scenario_timeout_checkpoint import capture_scenario_timeout, restore_scenario_timeout


@pytest.fixture
def environment(monkeypatch):
    pytest.importorskip('carla')
    py_trees = pytest.importorskip('py_trees')
    behaviors = pytest.importorskip('srunner.scenariomanager.scenarioatomics.atomic_behaviors')
    timer = pytest.importorskip('srunner.scenariomanager.timer')
    board = py_trees.blackboard.Blackboard()
    saved = dict(board.__dict__)
    board.__dict__.clear()
    monkeypatch.setattr(timer.GameTime, '_init', True)
    monkeypatch.setattr(timer.GameTime, '_current_game_time', 10.0)
    yield behaviors.ScenarioTimeout, timer.GameTime, board, py_trees
    board.__dict__.clear()
    board.__dict__.update(saved)


def test_running_timeout_rebases_elapsed_and_preserves_blackboard(environment):
    ScenarioTimeout, GameTime, board, py_trees = environment
    source = ScenarioTimeout(3.2, 'feedback_test')
    source.tick_once()
    GameTime._current_game_time = 11.5
    snapshot = capture_scenario_timeout(source, board)
    assert snapshot['elapsed_seconds'] == 1.5
    assert snapshot['blackboard']['ScenarioTimeout_feedback_test']['present'] is False

    def run(node, times):
        rows = []
        for moment in times:
            GameTime._current_game_time = moment
            if node.status == py_trees.common.Status.RUNNING:
                node.tick_once()
            rows.append((node.status.name, board.get('AC_SwitchActorBlockedTest'),
                         board.get('ScenarioTimeout_feedback_test')))
        return rows

    expected = run(source, [12.9, 13.19, 13.21, 13.3])
    assert expected[-1] == ('SUCCESS', True, True)
    GameTime._current_game_time = 3.0
    target = ScenarioTimeout(3.2, 'feedback_test')
    restore_scenario_timeout(target, board, snapshot)
    assert 'ScenarioTimeout_feedback_test' not in board.__dict__
    assert target.status == py_trees.common.Status.RUNNING
    actual = run(target, [4.4, 4.69, 4.71, 4.8])
    assert actual == expected

    naive = ScenarioTimeout(3.2, 'feedback_test')
    GameTime._current_game_time = 4.4
    naive.tick_once()
    GameTime._current_game_time = 4.71
    naive.tick_once()
    assert naive.status == py_trees.common.Status.RUNNING


def test_rejects_bad_target_and_uninitialized_clock(environment):
    ScenarioTimeout, GameTime, board, _ = environment
    source = ScenarioTimeout(5, 'one')
    source.tick_once()
    snapshot = capture_scenario_timeout(source, board)
    target = ScenarioTimeout(6, 'one')
    before = dict(board.__dict__)
    with pytest.raises(ValueError, match='incompatible'):
        restore_scenario_timeout(target, board, snapshot)
    assert board.__dict__ == before
    target = ScenarioTimeout(5, 'one')
    GameTime._init = False
    with pytest.raises(ValueError, match='not initialized'):
        restore_scenario_timeout(target, board, snapshot)


def test_preserves_present_none_timeout_flag(environment):
    ScenarioTimeout, GameTime, board, _ = environment
    source = ScenarioTimeout(5, 'one')
    source.tick_once()
    board.set('ScenarioTimeout_one', None)
    snapshot = capture_scenario_timeout(source, board)
    board.__dict__.pop('ScenarioTimeout_one')
    target = ScenarioTimeout(5, 'one')
    restore_scenario_timeout(target, board, snapshot)
    assert 'ScenarioTimeout_one' in board.__dict__ and board.get('ScenarioTimeout_one') is None
