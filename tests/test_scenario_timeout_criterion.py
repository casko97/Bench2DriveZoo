import pytest

from feedback_pipeline.scenario_timeout_criterion import capture_timeout_criterion, restore_timeout_criterion


@pytest.fixture
def environment(monkeypatch):
    pytest.importorskip('carla')
    py_trees = pytest.importorskip('py_trees')
    criteria = pytest.importorskip('srunner.scenariomanager.scenarioatomics.atomic_criteria')
    conditions = pytest.importorskip('srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions')
    timer = pytest.importorskip('srunner.scenariomanager.timer')
    board = py_trees.blackboard.Blackboard()
    saved = dict(board.__dict__)
    board.__dict__.clear()
    monkeypatch.setattr(timer.GameTime, '_last_frame', 0)
    yield py_trees, criteria, conditions, timer.GameTime, board
    board.__dict__.clear()
    board.__dict__.update(saved)


def build(env, scenario='controlled'):
    py_trees, criteria, conditions, _, _ = env
    criterion = criteria.ScenarioTimeoutTest(None, scenario)
    waiter = conditions.WaitForBlackboardVariable('route_controlled', False)
    tree = py_trees.composites.Parallel('criterion', policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ONE)
    tree.add_children([criterion, waiter])
    return tree, criterion


def test_restored_criterion_emits_same_relative_timeout_event(environment):
    _, _, _, GameTime, board = environment
    board.set('route_controlled', True)
    source, criterion = build(environment)
    source.tick_once()
    snapshot = capture_timeout_criterion(source, board, 'route_controlled')
    board.set('ScenarioTimeout_controlled', True)
    board.set('route_controlled', False)
    GameTime._last_frame = 123
    source.tick_once()
    event = criterion.events[0]
    assert (event.get_type().name, event.get_message(), event.get_frame() - 100) == (
        'SCENARIO_TIMEOUT', 'Agent timed out a scenario', 23)
    assert criterion.test_status == 'FAILURE' and criterion.actual_value == 1
    assert board.get('ScenarioTimeout_controlled') is None

    target, target_criterion = build(environment)
    restore_timeout_criterion(target, board, snapshot)
    board.set('ScenarioTimeout_controlled', True)
    board.set('route_controlled', False)
    GameTime._last_frame = 623
    target.tick_once()
    recreated = target_criterion.events[0]
    assert (recreated.get_type().name, recreated.get_message(), recreated.get_frame() - 600) == (
        event.get_type().name, event.get_message(), event.get_frame() - 100)
    assert target_criterion.test_status == criterion.test_status
    assert target_criterion.actual_value == criterion.actual_value
    assert board.get('ScenarioTimeout_controlled') is None


def test_rejects_incompatible_criterion_before_mutation(environment):
    _, _, _, _, board = environment
    board.set('route_controlled', True)
    source, _ = build(environment)
    source.tick_once()
    snapshot = capture_timeout_criterion(source, board, 'route_controlled')
    target, criterion = build(environment, scenario='different')
    before = dict(board.__dict__)
    with pytest.raises(ValueError, match='incompatible'):
        restore_timeout_criterion(target, board, snapshot)
    assert board.__dict__ == before and criterion.status.name == 'INVALID'


def test_no_timeout_flag_produces_no_event(environment):
    _, _, _, _, board = environment
    board.set('route_controlled', True)
    tree, criterion = build(environment)
    tree.tick_once()
    board.set('route_controlled', False)
    tree.tick_once()
    assert not criterion.events and criterion.test_status == 'SUCCESS' and criterion.actual_value == 0
