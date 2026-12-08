from types import SimpleNamespace

import pytest

import feedback_pipeline.scenario_triggerer_checkpoint as checkpoint


class Blackboard:
    def __init__(self):
        self.values = {'a': False, 'b': True}

    def get(self, name):
        return self.values.get(name)

    def set(self, name, value):
        self.values[name] = value
        return True


def location(x):
    return SimpleNamespace(x=float(x), y=0.0, z=0.0)


def target():
    return SimpleNamespace(_waypoints=[SimpleNamespace(location=location(x)) for x in (0, 1, 2)],
        _route_length=3, _distance=1.0, _blackboard_list=[('a', location(1)), ('b', location(2))],
        _current_index=1, _triggered_scenarios=['a'])


@pytest.fixture
def fake_support(monkeypatch):
    monkeypatch.setattr(checkpoint, '_check_supported', lambda _: None)


def test_restores_only_compatible_controlled_target(fake_support):
    node, board = target(), Blackboard()
    snapshot = checkpoint.capture_triggerer(node, board)
    node._current_index, node._triggered_scenarios = 0, []
    board.values.update(a=True, b=False)
    checkpoint.restore_triggerer(node, board, snapshot)
    assert checkpoint.capture_triggerer(node, board) == snapshot


def test_incompatible_target_and_missing_values_fail_before_mutation(fake_support):
    node, board = target(), Blackboard()
    snapshot = checkpoint.capture_triggerer(node, board)
    node._waypoints[1].location.x = 7
    before = checkpoint.capture_triggerer(node, board)
    with pytest.raises(ValueError, match='route or trigger registry'):
        checkpoint.restore_triggerer(node, board, snapshot)
    assert checkpoint.capture_triggerer(node, board) == before
    board.values.pop('a')
    with pytest.raises(ValueError, match='booleans'):
        checkpoint.capture_triggerer(node, board)


def test_invalid_snapshot_and_unsupported_class_are_rejected(fake_support, monkeypatch):
    node, board = target(), Blackboard()
    snapshot = checkpoint.capture_triggerer(node, board)
    with pytest.raises(ValueError, match='invalid triggerer state'):
        checkpoint.restore_triggerer(node, board, {**snapshot, 'current_index': -1})
    assert checkpoint.capture_triggerer(node, board) == snapshot
    monkeypatch.undo()
    with pytest.raises(ValueError, match='unsupported ScenarioTriggerer type'):
        checkpoint.capture_triggerer(node, board)


def test_restore_rolls_back_after_blackboard_write_failure(fake_support):
    class FailOnceBlackboard(Blackboard):
        fail = False
        def set(self, name, value):
            if self.fail and name == 'b':
                self.fail = False
                raise RuntimeError('write failure')
            return super().set(name, value)
    node, board = target(), FailOnceBlackboard()
    snapshot = checkpoint.capture_triggerer(node, board)
    node._current_index, node._triggered_scenarios = 0, []
    board.values.update(a=True, b=False)
    before = checkpoint.capture_triggerer(node, board)
    board.fail = True
    with pytest.raises(RuntimeError, match='write failure'):
        checkpoint.restore_triggerer(node, board, snapshot)
    assert checkpoint.capture_triggerer(node, board) == before


def test_real_scenario_triggerer_continuation_matches(monkeypatch):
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

    route = [(SimpleNamespace(location=Loc(x)), None) for x in range(0, 110, 10)]
    registry = [('feedback_test_trigger_a', Loc(20)), ('feedback_test_trigger_b', Loc(60)),
                ('feedback_test_trigger_c', Loc(80))]
    board = py_trees.blackboard.Blackboard()
    for name, _ in registry:
        board.set(name, False)
    actor = SimpleNamespace(location=Loc(0))
    source = module.ScenarioTriggerer(actor, route, list(registry), 2.0)
    for x in (0, 10, 20):
        actor.location = Loc(x)
        source.update()
    board.set(registry[0][0], False)  # finished but must not be re-triggered
    saved = checkpoint.capture_triggerer(source, board)
    expected = []
    for x in (20, 30, 40, 50, 60, 70, 80):
        actor.location = Loc(x)
        expected.append((str(source.update()), checkpoint.capture_triggerer(source, board)))
    assert expected[0][1]['blackboard'][registry[0][0]] is False
    target_actor = SimpleNamespace(location=Loc(20))
    restored = module.ScenarioTriggerer(target_actor, route, list(registry), 2.0)
    checkpoint.restore_triggerer(restored, board, saved)
    actual = []
    for x in (20, 30, 40, 50, 60, 70, 80):
        target_actor.location = Loc(x)
        actual.append((str(restored.update()), checkpoint.capture_triggerer(restored, board)))
    assert actual == expected
