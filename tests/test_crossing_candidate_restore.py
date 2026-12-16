from types import SimpleNamespace

import pytest

import feedback_pipeline.crossing_candidate_restore as restore


def inputs():
    control = SimpleNamespace(direction=SimpleNamespace(x=0., y=1., z=0.), speed=2., jump=False)
    walker = SimpleNamespace(is_alive=True, get_control=lambda: control)
    node = SimpleNamespace(_actor=walker)
    inner = SimpleNamespace(children=[None] * 4 + [node])
    outer = SimpleNamespace(children=[None, inner])
    selected = {'training_ready': False, 'source_frame': 5, 'walker': {'state': {'actor_id': 7, 'control': {
        'direction': [0., 1., 0.], 'speed': 2., 'jump': False}}, 'source_game_time': 3.},
        'background': {'all_actors': [], 'opposite_actors': [], 'stopped_actors': [], 'stopped_back_actors': [],
                       'road_sources': [], 'opposite_sources': [], 'speed_percentages': []},
        'background_requests': {}, 'inner_children': [], 'outer_children': []}
    args = dict(board=None, world_map=None, background=None, actor_mapping={7: walker},
                source_class=None, numpy=None, outer=outer, inner=inner, walker=walker,
                target_game_time=3., location_factory=None, control_factory=None,
                source_world={'kind': 'frame', 'frame': 5, 'end_frame': 5, 'failures': [],
                              'actors': [{'id': 7, 'type': 'walker.pedestrian.0007'}]})
    return selected, args, control


def test_missing_walker_control_rejects_before_any_background_mutation(monkeypatch):
    selected, args, control = inputs()
    control.speed = 0.
    monkeypatch.setattr(restore, 'restore_background_candidate', lambda *_: pytest.fail('must not mutate'))
    with pytest.raises(ValueError, match='control has not been restored'):
        restore.restore_crossing_candidate(selected, **args)


def test_failure_requires_discarding_partly_modified_world(monkeypatch):
    selected, args, _ = inputs()
    events = []
    monkeypatch.setattr(restore, 'restore_background_candidate', lambda *_: events.append('background'))
    monkeypatch.setattr(restore, 'resume_running_background', lambda *_: None)
    def fail_requests(*_):
        raise ValueError('bad waypoint')
    monkeypatch.setattr(restore, 'restore_crossing_requests', fail_requests)
    with pytest.raises(RuntimeError, match='discard the disposable world'):
        restore.restore_crossing_candidate(selected, **args)
    assert events == ['background']
