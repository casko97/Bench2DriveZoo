import copy
from types import SimpleNamespace
import pytest

from feedback_pipeline.benchmark_failed_spawn_batch import (project_failed_spawn_batch, execute_failed_spawn_batch,
                                                             build_carla_spawn)


def rows():
    command = {'type': 'SpawnActor', 'parent_id': None,
               'transform': {'location': [1., 2., 3.], 'rotation': [0., 0., 0.]},
               'blueprint': {'id': 'vehicle.test', 'attributes': [
                   {'id': 'role_name', 'type': 'String', 'value': 'background', 'modifiable': True}]},
               'do_after': [{'type': 'SetAutopilot', 'actor_id': 0, 'enabled': True, 'tm_port': 8000}]}
    begin = {'kind': 'batch_rpc_begin', 'call_id': 2, 'thread_id': 1, 'sequence': 4,
             'frame': 10, 'do_tick': False, 'commands': [command]}
    end = {'kind': 'batch_rpc_end', 'call_id': 2, 'thread_id': 1, 'sequence': 5,
           'frame': 10, 'error': None, 'responses': [{'actor_id': 0, 'error': 'spawn failed'}]}
    return begin, end


def test_project_and_execute_failed_batch_checks_responses_and_tick():
    plan = project_failed_spawn_batch(*rows())
    result = execute_failed_spawn_batch(plan, frame=lambda: 20, make_spawn=lambda command: command,
                                        apply_batch=lambda commands, tick: [{'actor_id': 0, 'error': 'spawn failed'}])
    assert result['failed_commands'] == 1 and not result['training_ready']
    with pytest.raises(RuntimeError, match='results or frame'):
        execute_failed_spawn_batch(plan, frame=lambda: 20, make_spawn=lambda command: command,
                                   apply_batch=lambda commands, tick: [{'actor_id': 5, 'error': ''}])


def test_rejects_success_unknown_chain_and_mutated_plan():
    begin, end = rows()
    end['responses'][0] = {'actor_id': 8, 'error': ''}
    with pytest.raises(ValueError, match='contains success'):
        project_failed_spawn_batch(begin, end)
    begin, end = rows()
    begin['commands'][0]['do_after'].append({'type': 'DestroyActor', 'actor_id': 0})
    with pytest.raises(ValueError, match='chained command'):
        project_failed_spawn_batch(begin, end)
    plan = project_failed_spawn_batch(*rows())
    modified = copy.deepcopy(plan)
    modified['replayable_benchmark_journal'] = True
    with pytest.raises(ValueError, match='modified batch plan'):
        execute_failed_spawn_batch(modified, frame=lambda: 1, make_spawn=lambda x: x, apply_batch=lambda x, y: [])


def test_build_spawn_checks_blueprint_and_remaps_tm_port(monkeypatch):
    from feedback_pipeline import benchmark_spawn_recipe_trace
    begin, _ = rows()
    command = begin['commands'][0]
    blueprint = SimpleNamespace(set_attribute=lambda key, value: None)
    monkeypatch.setattr(benchmark_spawn_recipe_trace, '_blueprint', lambda _: command['blueprint'])
    class Spawn:
        def __init__(self, bp, transform):
            self.bp, self.transform = bp, transform
        def then(self, chain):
            self.chain = chain
            return self
    carla = SimpleNamespace(Location=lambda **kw: kw, Rotation=lambda **kw: kw,
        Transform=lambda loc, rot: (loc, rot), command=SimpleNamespace(SpawnActor=Spawn,
        FutureActor=0, SetAutopilot=lambda *args: args))
    result = build_carla_spawn(command, carla=carla,
                               blueprint_library=SimpleNamespace(find=lambda ident: blueprint), target_tm_port=9000)
    assert result.transform == ({'x': 1., 'y': 2., 'z': 3.}, {'pitch': 0., 'yaw': 0., 'roll': 0.})
    assert result.chain == (0, True, 9000)
    monkeypatch.setattr(benchmark_spawn_recipe_trace, '_blueprint', lambda _: {'id': 'wrong', 'attributes': []})
    with pytest.raises(ValueError, match='blueprint attributes differ'):
        build_carla_spawn(command, carla=carla,
                          blueprint_library=SimpleNamespace(find=lambda ident: blueprint), target_tm_port=9000)
