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
