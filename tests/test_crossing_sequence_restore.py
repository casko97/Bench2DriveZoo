import py_trees
import pytest

from feedback_pipeline.crossing_sequence_restore import (EXPECTED, OUTER_EXPECTED, resume_crossing_sequence,
    resume_crossing_outer_sequence, select_crossing_restore_components, bind_crossing_world_observation)


def crossing():
    status = py_trees.common.Status
    calls = []
    sequence = py_trees.composites.Sequence('CrossingActor')
    children = []
    for index, (name, qualified) in enumerate(EXPECTED):
        if index == 2:
            child = py_trees.composites.Parallel(name)
        else:
            module, clsname = qualified.rsplit('.', 1)
            def update(self, i=index):
                calls.append(i)
                return status.RUNNING if i == 4 else status.SUCCESS
            cls = type(clsname, (py_trees.behaviour.Behaviour,), {'__module__': module, 'update': update})
            child = cls(name)
        sequence.add_child(child)
        children.append(child)
    children[4].status = status.RUNNING
    rows = [{'name': name, 'type': kind,
             'status': 'SUCCESS' if i < 4 else ('RUNNING' if i == 4 else 'INVALID')}
            for i, (name, kind) in enumerate(EXPECTED)]
    return sequence, children, rows, calls


def test_resumed_sequence_ticks_walker_without_repeating_setup():
    sequence, children, rows, calls = crossing()
    resume_crossing_sequence(sequence, rows, children[4])
    list(sequence.tick())
    assert calls == [4]
    assert sequence.status == py_trees.common.Status.RUNNING
    assert sequence.current_index == 4


def test_wrong_observation_is_rejected_without_partial_restore():
    sequence, children, rows, calls = crossing()
    rows[3]['status'] = 'RUNNING'
    with pytest.raises(ValueError):
        resume_crossing_sequence(sequence, rows, children[4])
    assert sequence.status == py_trees.common.Status.INVALID
    assert all(c.status == py_trees.common.Status.INVALID for c in children[:4])
    assert calls == []


def test_outer_sequence_resumes_inner_without_retriggering():
    inner, children, rows, calls = crossing()
    resume_crossing_sequence(inner, rows, children[4])
    outer = py_trees.composites.Sequence('CrossingActor')
    trigger = py_trees.composites.Parallel('ScenarioTrigger')
    end = py_trees.composites.Sequence('Sequence')
    outer.add_children([trigger, inner, end])
    observed = [dict(name=name, type=kind, status=status) for name, kind, status in OUTER_EXPECTED]
    resume_crossing_outer_sequence(outer, observed, inner)
    list(outer.tick())
    assert calls == [4]
    assert outer.current_index == 1 and inner.current_index == 4
    assert trigger.status == py_trees.common.Status.SUCCESS


def test_outer_sequence_rejects_trigger_not_finished():
    inner, children, rows, _ = crossing()
    resume_crossing_sequence(inner, rows, children[4])
    outer = py_trees.composites.Sequence('CrossingActor')
    outer.add_children([py_trees.composites.Parallel('ScenarioTrigger'), inner,
                        py_trees.composites.Sequence('Sequence')])
    observed = [dict(name=name, type=kind, status=status) for name, kind, status in OUTER_EXPECTED]
    observed[0]['status'] = 'RUNNING'
    with pytest.raises(ValueError):
        resume_crossing_outer_sequence(outer, observed, inner)
    assert outer.status == py_trees.common.Status.INVALID


def test_select_components_requires_matching_topology_and_observed_requests(monkeypatch):
    import feedback_pipeline.walker_behavior_restore as walker_restore
    monkeypatch.setattr(walker_restore, 'select_running_walker_state',
                        lambda *_: {'path': [2, 1, 4], 'state': {}, 'source_frame': 5})
    outer = [dict(path=[2, i], name=n, type=t, status=s) for i, (n, t, s) in enumerate(OUTER_EXPECTED)]
    inner = [dict(path=[2, 1, i], name=n, type=t,
                  status='SUCCESS' if i < 4 else ('RUNNING' if i == 4 else 'INVALID'))
             for i, (n, t) in enumerate(EXPECTED)]
    background = {'path': [1], 'type': 'srunner.scenarios.background_activity.BackgroundBehavior',
                  'status': 'RUNNING', 'state_observation': {'status': 'partial', 'state': {
                      'schema': 'feedback-background-observation-v1', 'active_junctions': []}}}
    inventory = {'nodes': outer + inner + [background], 'crossing_background_requests': {
        'status': 'observed', 'leave_space_in_front': None, 'leave_crossing_space': None}}
    assert select_crossing_restore_components(inventory, 7, 5)['training_ready'] is False
    background['path'] = [9, 1]
    with pytest.raises(ValueError, match='background manager'):
        select_crossing_restore_components(inventory, 7, 5)
    background['path'] = [1]
    del inventory['crossing_background_requests']
    with pytest.raises(ValueError, match='request observation missing'):
        select_crossing_restore_components(inventory, 7, 5)
    inventory['crossing_background_requests'] = {'status': 'observed', 'leave_space_in_front': None,
                                                  'leave_crossing_space': None}
    inner[0]['status'] = 'RUNNING'
    with pytest.raises(ValueError, match='topology or statuses'):
        select_crossing_restore_components(inventory, 7, 5)


def test_world_binding_rejects_missing_or_wrong_type_actor():
    selected = {'source_frame': 5, 'training_ready': False, 'walker': {'state': {'actor_id': 7}},
                'background': {'all_actors': [4], 'opposite_actors': [], 'stopped_actors': [],
                    'stopped_back_actors': [], 'road_sources': [], 'opposite_sources': [],
                    'speed_percentages': []}}
    frame = {'kind': 'frame', 'frame': 5, 'end_frame': 5, 'failures': [], 'actors': [
        {'id': 4, 'type': 'vehicle.test'}, {'id': 7, 'type': 'walker.pedestrian.0007'}]}
    assert bind_crossing_world_observation(selected, frame)['background_actor_ids'] == [4]
    frame['actors'][0]['type'] = 'static.prop.test'
    with pytest.raises(ValueError, match='non-vehicle'):
        bind_crossing_world_observation(selected, frame)
    frame['actors'].pop()
    with pytest.raises(ValueError, match='absent'):
        bind_crossing_world_observation(selected, frame)
