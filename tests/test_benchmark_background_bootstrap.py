import copy
import pytest
from feedback_pipeline.benchmark_background_bootstrap import (project_background_bootstrap,
    execute_background_bootstrap, validate_observed_prefix_coverage, audit_actor_mutation_support)


def rows():
    bp = {'id': 'vehicle.test', 'attributes': [{'id': 'role_name', 'type': 'String',
                                                'value': 'background', 'modifiable': True}]}
    request = {'tick': False, 'autopilot': True, 'random_location': False, 'rolename': 'background',
               'spawn_point': {'location': [1., 2., 3.], 'rotation': [0., 0., 0.]}}
    return [{'kind': 'spawn_recipe_begin', 'frame': 10, 'sequence': 1, 'call_id': 2, 'request': request},
            {'kind': 'spawn_blueprint_resolved', 'frame': 10, 'sequence': 2, 'call_id': 2, 'blueprint': bp},
            {'kind': 'spawn_recipe_end', 'frame': 10, 'sequence': 3, 'call_id': 2, 'error': None,
             'actor': {'id': 42, 'type': 'vehicle.test', 'attributes': {'role_name': 'background'}}},
            {'kind': 'background_tm_begin', 'frame': 10, 'sequence': 4, 'call_id': 1,
             'method': 'auto_lane_change', 'args': [{'actor_id': 42}, False], 'kwargs': {}},
            {'kind': 'background_tm_end', 'frame': 10, 'sequence': 5, 'call_id': 1,
             'method': 'auto_lane_change', 'method_error': None, 'result': None}]


def test_coverage_rejects_operations_not_selected_before_boundary():
    records = [
        {'kind': 'spawn_recipe_begin', 'frame': 2, 'sequence': 0, 'request': {'rolename': 'hero'}},
        {'kind': 'batch_rpc_begin', 'frame': 10, 'sequence': 5, 'call_id': 1, 'commands': [{}]},
        {'kind': 'batch_rpc_end', 'frame': 10, 'sequence': 7, 'call_id': 1},
        {'kind': 'spawn_recipe_begin', 'frame': 10, 'sequence': 9, 'request': {'rolename': 'background'}},
        {'kind': 'submitted_control', 'frame': 11, 'sequence': 14},
        {'kind': 'background_tm_begin', 'frame': 11, 'sequence': 15},
    ]
    frames = [{'frame': 10, 'sequence': 12}, {'frame': 11, 'sequence': 16},
              {'frame': 12, 'sequence': 20}]
    def check():
        return validate_observed_prefix_coverage(records, frames, batch_begin=records[1],
                                                 batch_end=records[2], stop_frame=12)
    assert check()['selected_background_operations'] == 2
    records.append({'kind': 'target_velocity_begin', 'frame': 11, 'sequence': 13})
    with pytest.raises(ValueError, match='uncovered observed'):
        check()
    records.pop()
    records.append({'kind': 'batch_rpc_begin', 'frame': 11, 'sequence': 17, 'commands': [{}]})
    with pytest.raises(ValueError, match='uncovered nonempty batch'):
        check()


def test_actor_mutation_coverage_rejects_unhandled_and_crossing_calls():
    begin = {'kind': 'actor_mutation_begin', 'call_id': 2, 'sequence': 3, 'frame': 9,
             'actor_id': 10, 'actor_type': 'spectator', 'method': 'set_transform'}
    end = {'kind': 'actor_mutation_end', 'call_id': 2, 'sequence': 4, 'frame': 9,
           'actor_id': 10, 'actor_type': 'spectator', 'method': 'set_transform', 'error': None}
    assert audit_actor_mutation_support([begin, end], stop_frame=10, stop_sequence=8)['skipped_spectator_transforms'] == 1
    begin['actor_type'] = end['actor_type'] = 'vehicle.test'
    with pytest.raises(ValueError, match='unhandled actor mutation'):
        audit_actor_mutation_support([begin, end], stop_frame=10, stop_sequence=8)
    begin['actor_type'] = end['actor_type'] = 'spectator'
    end['sequence'] = 9
    with pytest.raises(ValueError, match='crossing'):
        audit_actor_mutation_support([begin, end], stop_frame=10, stop_sequence=8)
    del begin['actor_type']
    del end['actor_type']
    end['sequence'] = 4
    with pytest.raises(ValueError, match='unhandled actor mutation'):
        audit_actor_mutation_support([begin, end], stop_frame=10, stop_sequence=8)


def test_projects_and_executes_spawn_followed_by_tm_setting():
    plan = project_background_bootstrap(rows(), frame=10, after_sequence=0, before_sequence=6)
    calls = []
    result = execute_background_bootstrap(plan, frame=lambda: 50, spawn=lambda item: 'actor',
        configure=lambda actor, method, value: calls.append((actor, method, value)))
    assert result == {42: 'actor'} and calls == [('actor', 'auto_lane_change', False)]
    assert not plan['replayable_benchmark_journal']


def test_rejects_cross_frame_and_unmapped_or_unknown_tm_operations():
    r = rows()
    r[2]['frame'] += 1
    with pytest.raises(ValueError, match='cross-frame'):
        project_background_bootstrap(r, frame=10, after_sequence=0, before_sequence=6)
    r = rows()
    r[3]['args'][0]['actor_id'] = 99
    with pytest.raises(ValueError, match='traffic manager call'):
        project_background_bootstrap(r, frame=10, after_sequence=0, before_sequence=6)
    r = rows()
    r[3]['method'] = r[4]['method'] = 'unsupported'
    with pytest.raises(ValueError, match='traffic manager call'):
        project_background_bootstrap(r, frame=10, after_sequence=0, before_sequence=6)


def test_executor_rejects_tick_advance():
    plan = project_background_bootstrap(rows(), frame=10, after_sequence=0, before_sequence=6)
    ticks = iter([50, 51])
    with pytest.raises(RuntimeError, match='world advanced'):
        execute_background_bootstrap(copy.deepcopy(plan), frame=lambda: next(ticks),
                                      spawn=lambda item: 'actor', configure=lambda *_: None)


def test_projects_and_executes_observed_target_velocity():
    r = rows()
    r += [{'kind': 'target_velocity_begin', 'frame': 10, 'sequence': 6, 'call_id': 9, 'thread_id': 3,
           'actor_id': 42, 'velocity': [.2, 0., 0.]},
          {'kind': 'target_velocity_end', 'frame': 10, 'sequence': 7, 'call_id': 9, 'thread_id': 3,
           'actor_id': 42, 'error': None, 'returned_none': True}]
    plan = project_background_bootstrap(r, frame=10, after_sequence=0, before_sequence=8)
    calls = []
    execute_background_bootstrap(plan, frame=lambda: 50, spawn=lambda _: 'actor', configure=lambda *_: None,
                                 set_velocity=lambda actor, velocity: calls.append((actor, velocity)))
    assert calls == [('actor', [.2, 0., 0.])]
    r[-1]['actor_id'] = 999
    with pytest.raises(ValueError, match='target velocity'):
        project_background_bootstrap(r, frame=10, after_sequence=0, before_sequence=8)


def test_existing_actor_speed_update_is_projected_and_applied():
    r = [{'kind': 'background_tm_begin', 'frame': 11, 'sequence': 10, 'call_id': 3,
          'method': 'set_desired_speed', 'args': [{'actor_id': 42}, 60.], 'kwargs': {}},
         {'kind': 'background_tm_end', 'frame': 11, 'sequence': 11, 'call_id': 3,
          'method': 'set_desired_speed', 'method_error': None, 'result': None}]
    plan = project_background_bootstrap(r, frame=11, after_sequence=9, before_sequence=12, initial_actor_ids=[42])
    calls = []
    execute_background_bootstrap(plan, frame=lambda: 51, spawn=lambda _: None, initial_actors={42: 'actor'},
                                 configure=lambda actor, method, value: calls.append((actor, method, value)))
    assert calls == [('actor', 'set_desired_speed', 60.)]
    r[0]['args'][1] = -1
    with pytest.raises(ValueError, match='traffic manager value'):
        project_background_bootstrap(r, frame=11, after_sequence=9, before_sequence=12, initial_actor_ids=[42])
def test_continuation_preflight_requires_next_frame_and_unique_controls():
    from feedback_pipeline.benchmark_background_bootstrap import validate_continuation
    frames = [{'frame': n} for n in range(10, 14)]
    controls = [{'kind': 'submitted_control', 'frame': n} for n in range(10, 13)]
    validate_continuation(frames, controls, batch_frame=10, follow_frames=2)
    with pytest.raises(ValueError, match='missing at 13'):
        validate_continuation(frames, controls, batch_frame=10, follow_frames=3)
    with pytest.raises(ValueError, match='duplicate'):
        validate_continuation(frames, controls + [controls[-1]], batch_frame=10, follow_frames=2)

