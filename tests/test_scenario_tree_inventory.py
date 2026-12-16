from types import SimpleNamespace

import pytest

from feedback_pipeline.scenario_tree_inventory import observe_scenario_tree


class World:
    def __init__(self):
        self.frame = 5

    def get_snapshot(self):
        return SimpleNamespace(frame=self.frame)


def node(name, children=()):
    return SimpleNamespace(name=name, status=SimpleNamespace(name='RUNNING'), children=children)


def test_observes_tree_topology_without_claiming_checkpoint():
    result = observe_scenario_tree(World(), node('root', [node('first'), node('second', [node('leaf')])]))
    assert [item['path'] for item in result['nodes']] == [[], [0], [1], [1, 0]]
    assert [item['name'] for item in result['nodes']] == ['root', 'first', 'second', 'leaf']
    assert all(item['status'] == 'RUNNING' for item in result['nodes'])
    assert result['same_frame'] and not result['truncated'] and not result['errors']
    assert result['checkpoint_capture_allowed'] is False


def test_truncation_shared_nodes_and_absent_tree_are_reported():
    child = node('child')
    root = node('root', [child, child])
    assert observe_scenario_tree(World(), root, max_nodes=1)['truncated']
    assert 'shared node' in observe_scenario_tree(World(), root)['errors'][0]
    assert observe_scenario_tree(World(), None)['errors'] == ['scenario tree is absent']
    with pytest.raises(ValueError):
        observe_scenario_tree(World(), root, max_nodes=True)


def test_frame_changes_are_reported():
    world = World()
    class ChangingNode:
        name = 'changing'
        status = 'RUNNING'
        @property
        def children(self):
            world.frame += 1
            return []
    result = observe_scenario_tree(world, ChangingNode())
    assert (result['start_frame'], result['end_frame'], result['same_frame']) == (5, 6, False)


def test_scenario_clock_is_reported_or_explicitly_unavailable(monkeypatch):
    import sys
    from types import ModuleType
    for name in ('srunner', 'srunner.scenariomanager', 'srunner.scenariomanager.timer'):
        monkeypatch.setitem(sys.modules, name, ModuleType(name))
    timer = sys.modules['srunner.scenariomanager.timer']
    timer.GameTime = SimpleNamespace(get_time=lambda: 12.5)
    result = observe_scenario_tree(World(), node('root'), include_node_state=True)
    assert result['scenario_game_time'] == {'status': 'observed', 'seconds': 12.5}
    timer.GameTime = SimpleNamespace(get_time=lambda: float('nan'))
    result = observe_scenario_tree(World(), node('root'), include_node_state=True)
    assert result['scenario_game_time']['status'] == 'unavailable'
    assert 'invalid ScenarioRunner game time' in result['scenario_game_time']['reason']


def test_state_observation_is_opt_in_and_reports_each_node(monkeypatch):
    from feedback_pipeline import scenario_tree_state_observation as observations
    calls = []
    def observe(node, node_type):
        calls.append(node.name)
        return {'status': 'observed', 'state': {'name': node.name}}
    monkeypatch.setattr(observations, 'observe_node_state', observe)
    root = node('root', [node('child')])
    default = observe_scenario_tree(World(), root)
    assert not calls
    assert all('state_observation' not in entry for entry in default['nodes'])
    result = observe_scenario_tree(World(), root, include_node_state=True)
    assert calls == ['root', 'child']
    assert [entry['state_observation']['state']['name'] for entry in result['nodes']] == calls
    assert result['checkpoint_capture_allowed'] is False
    with pytest.raises(ValueError):
        observe_scenario_tree(World(), root, include_node_state=1)


def test_unsupported_and_failed_node_observations_are_explicit(monkeypatch):
    from feedback_pipeline import scenario_tree_state_observation as observations
    from feedback_pipeline import drive_distance_checkpoint
    assert observations.observe_node_state(node('other'), 'other.Type')['status'] == 'unsupported'
    def fail(_):
        raise ValueError('incompatible state')
    monkeypatch.setattr(drive_distance_checkpoint, 'capture_drive_distance', fail)
    type_name = drive_distance_checkpoint.SUPPORTED_TYPE
    assert observations.observe_node_state(node('distance'), type_name) == {
        'status': 'error', 'reason': 'ValueError: incompatible state'}
    monkeypatch.setattr(drive_distance_checkpoint, 'capture_drive_distance', lambda _: {'bad': float('nan')})
    assert observations.observe_node_state(node('distance'), type_name)['status'] == 'error'


@pytest.mark.parametrize('storage, expected', [
    ({}, {'present': False, 'value': None, 'value_type': 'NoneType'}),
    ({'AC_SwitchActorBlockedTest': None}, {'present': True, 'value': None, 'value_type': 'NoneType'}),
    ({'AC_SwitchActorBlockedTest': False}, {'present': True, 'value': False, 'value_type': 'bool'}),
    ({'AC_SwitchActorBlockedTest': 'bad'}, {'present': True, 'value': None, 'value_type': 'str'}),
])
def test_timeout_error_reports_switch_presence_and_value(monkeypatch, storage, expected):
    import sys
    from feedback_pipeline import scenario_timeout_checkpoint as timeout
    from feedback_pipeline import scenario_tree_state_observation as observations
    board = SimpleNamespace(**storage)
    monkeypatch.setitem(sys.modules, 'py_trees', SimpleNamespace(
        blackboard=SimpleNamespace(Blackboard=lambda: board),
        common=SimpleNamespace(Status=SimpleNamespace(INVALID=object()))))
    def fail(_node, _board, **_kwargs):
        raise ValueError('unsupported switch')
    monkeypatch.setattr(timeout, 'capture_scenario_timeout', fail)
    result = observations.observe_node_state(node('timeout'), timeout.SUPPORTED_TYPE)
    assert result['status'] == 'error'
    assert result['blocked_test_switch'] == expected


def test_coupled_observation_rejects_ambiguous_pairs():
    from feedback_pipeline.scenario_tree_state_observation import observe_blocked_timeout_pair
    timeout = 'srunner.scenariomanager.scenarioatomics.atomic_behaviors.ScenarioTimeout'
    blocked = 'srunner.scenariomanager.scenarioatomics.atomic_criteria.ActorBlockedTest'
    entries = [([0], node('t'), timeout, 'RUNNING'), ([1], node('b'), blocked, 'RUNNING'),
               ([2], node('other'), timeout, 'RUNNING')]
    result = observe_blocked_timeout_pair(entries)
    assert result['status'] == 'unsupported' and result['running_timeouts'] == 2
