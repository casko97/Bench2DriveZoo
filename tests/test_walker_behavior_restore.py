from types import SimpleNamespace as NS

import py_trees
import pytest

from feedback_pipeline.walker_behavior_restore import restore_running_walker
from feedback_pipeline.walker_behavior_restore import _check_supported
from feedback_pipeline.walker_behavior_restore import select_running_walker_state, NODE_TYPE


class KeepVelocity:
    pass


KeepVelocity.__module__ = 'srunner.scenariomanager.scenarioatomics.atomic_behaviors'


def test_rejects_unrecognized_implementation():
    with pytest.raises(ValueError, match='KeepVelocity'):
        _check_supported(KeepVelocity())


def test_select_requires_aligned_clock_and_unique_running_actor():
    entry = {'type': NODE_TYPE, 'status': 'RUNNING', 'path': [2, 1],
             'state_observation': {'status': 'partial', 'state': {'actor_id': 7}}}
    inventory = {'schema': 'feedback-scenario-tree-inventory-v1', 'start_frame': 20, 'end_frame': 20,
                 'same_frame': True, 'truncated': False, 'errors': [], 'nodes': [entry],
                 'scenario_game_time': {'status': 'observed', 'seconds': 3.5}}
    assert select_running_walker_state(inventory, 7, 20)['source_game_time'] == 3.5
    inventory['nodes'].append(entry)
    with pytest.raises(ValueError, match='one running'):
        select_running_walker_state(inventory, 7, 20)
    inventory['nodes'].pop()
    inventory['scenario_game_time']['status'] = 'unavailable'
    with pytest.raises(ValueError, match='clock'):
        select_running_walker_state(inventory, 7, 20)


def test_restores_running_state_with_actor_mapping_and_rebased_clock(monkeypatch):
    monkeypatch.setattr('feedback_pipeline.walker_behavior_restore._check_supported', lambda _: None)
    actor = NS(id=99, is_alive=True)
    node = KeepVelocity()
    node.__dict__.update(_actor=actor, _type='walker', status=py_trees.common.Status.INVALID,
        _distance=0, _start_time=0, _location=None, _target_velocity=2., _forced_speed=False,
        _duration=10., _target_distance=20.,
        _control=NS(direction=NS(x=0., y=1., z=0.), speed=0., jump=False))
    state = {'actor_id': 7, 'target_velocity': 2., 'forced_speed': False, 'duration': 10.,
             'target_distance': 20., 'distance': 3., 'start_time': 4.,
             'previous_location': [1., 2., 3.],
             'control': {'direction': [0., 1., 0.], 'speed': 2., 'jump': False}}
    kwargs = dict(source_game_time=7., target_game_time=20., source_actor_id=7, target_actor=actor,
                  location_factory=lambda *v: v, control_factory=lambda *v: v)
    bad = dict(state, actor_id=8)
    with pytest.raises(ValueError, match='source actor'):
        restore_running_walker(node, bad, **kwargs)
    assert node.status == py_trees.common.Status.INVALID and node._location is None
    with pytest.raises(ValueError, match='termination limits'):
        restore_running_walker(node, dict(state, distance=21.), **kwargs)
    assert node.status == py_trees.common.Status.INVALID and node._location is None
    result = restore_running_walker(node, state, **kwargs)
    assert result['elapsed_seconds'] == 3.
    assert node._start_time == 17. and node._distance == 3.
    assert node._location == (1., 2., 3.) and node.status == py_trees.common.Status.RUNNING
