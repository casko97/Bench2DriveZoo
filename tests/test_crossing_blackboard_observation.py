from types import SimpleNamespace

import py_trees
import pytest

from feedback_pipeline.crossing_blackboard_observation import observe_crossing_requests
from feedback_pipeline.crossing_blackboard_restore import restore_crossing_requests
from feedback_pipeline.scenario_tree_inventory import observe_scenario_tree


def test_observes_pending_requests_without_consuming_them():
    board = py_trees.blackboard.Blackboard()
    keys = ('BA_LeaveSpaceInFront', 'BA_LeaveCrossingSpace')
    previous = [board.get(k) for k in keys]
    location = SimpleNamespace(x=1., y=2., z=3.)
    rotation = SimpleNamespace(pitch=0., yaw=90., roll=0.)
    waypoint = SimpleNamespace(road_id=12, section_id=0, lane_id=1, s=8.,
                               transform=SimpleNamespace(location=location, rotation=rotation))
    try:
        board.set(keys[0], 22.)
        board.set(keys[1], waypoint)
        result = observe_crossing_requests(board)
        assert result['leave_space_in_front'] == 22.
        assert result['leave_crossing_space']['location'] == [1., 2., 3.]
        assert board.get(keys[1]) is waypoint
        board.set(keys[0], None)
        board.set(keys[1], None)
        assert observe_crossing_requests(board)['leave_crossing_space'] is None
        board.set(keys[0], [22.])
        with pytest.raises(ValueError):
            observe_crossing_requests(board)
    finally:
        for key, value in zip(keys, previous):
            board.set(key, value)


def test_restore_resolves_pending_waypoint_and_rejects_mismatch_before_writing():
    board = py_trees.blackboard.Blackboard()
    keys = ('BA_LeaveSpaceInFront', 'BA_LeaveCrossingSpace')
    previous = [board.get(k) for k in keys]
    waypoint = SimpleNamespace(road_id=12, section_id=0, lane_id=1, s=8.,
        transform=SimpleNamespace(location=SimpleNamespace(x=1., y=2., z=3.),
                                  rotation=SimpleNamespace(pitch=0., yaw=90., roll=0.)))
    map_stub = SimpleNamespace(get_waypoint_xodr=lambda *_: waypoint)
    try:
        board.set(keys[0], 22.)
        board.set(keys[1], waypoint)
        source = observe_crossing_requests(board)
        board.set(keys[0], None)
        board.set(keys[1], None)
        bad = dict(source, leave_crossing_space=dict(source['leave_crossing_space'], s=9.))
        with pytest.raises(ValueError):
            restore_crossing_requests(board, bad, map_stub)
        assert all(board.get(key) is None for key in keys)
        assert restore_crossing_requests(board, source, map_stub)['training_ready'] is False
        assert board.get(keys[0]) == 22. and board.get(keys[1]) is waypoint
        with pytest.raises(ValueError):
            restore_crossing_requests(board, source, map_stub)
    finally:
        for key, value in zip(keys, previous):
            board.set(key, value)


def test_crossing_inventory_includes_pending_requests():
    board = py_trees.blackboard.Blackboard()
    keys = ('BA_LeaveSpaceInFront', 'BA_LeaveCrossingSpace')
    previous = [board.get(k) for k in keys]
    try:
        board.set(keys[0], 12.)
        board.set(keys[1], None)
        world = SimpleNamespace(get_snapshot=lambda: SimpleNamespace(frame=42))
        root = py_trees.behaviours.Running(name='AdversaryCrossing')
        inventory = observe_scenario_tree(world, root, include_node_state=True)
        assert inventory['crossing_background_requests']['leave_space_in_front'] == 12.
        assert inventory['crossing_background_requests']['leave_crossing_space'] is None
        assert board.get(keys[0]) == 12.
    finally:
        for key, value in zip(keys, previous):
            board.set(key, value)
