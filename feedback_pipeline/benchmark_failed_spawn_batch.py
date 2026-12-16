"""Project a fully failed same-frame spawn batch for controlled experiments.

This is one component of an observed prefix, not a complete replay journal.
It does not establish that the source world can be recreated.
"""
import copy
import math


def project_failed_spawn_batch(begin, end):
    if (not isinstance(begin, dict) or not isinstance(end, dict) or
            begin.get('kind') != 'batch_rpc_begin' or end.get('kind') != 'batch_rpc_end' or
            type(begin.get('call_id')) is not int or begin.get('call_id') != end.get('call_id') or
            type(begin.get('thread_id')) is not int or begin.get('thread_id') != end.get('thread_id') or
            type(begin.get('sequence')) is not int or type(end.get('sequence')) is not int or
            begin['sequence'] >= end['sequence'] or type(begin.get('frame')) is not int or
            begin['frame'] != end.get('frame') or begin.get('do_tick') is not False or
            end.get('error') is not None):
        raise ValueError('unsupported batch boundaries')
    commands, responses = begin.get('commands'), end.get('responses')
    if not isinstance(commands, list) or not commands or not isinstance(responses, list) or len(commands) != len(responses):
        raise ValueError('missing or incomplete batch responses')
    for command, response in zip(commands, responses):
        if (not isinstance(command, dict) or set(command) != {'type', 'blueprint', 'transform', 'parent_id', 'do_after'} or
                command.get('type') != 'SpawnActor' or
                command.get('parent_id') is not None):
            raise ValueError('unsupported spawn command')
        pose = command.get('transform')
        if not isinstance(pose, dict) or set(pose) != {'location', 'rotation'}:
            raise ValueError('invalid spawn transform')
        for field in ('location', 'rotation'):
            value = pose[field]
            if (not isinstance(value, list) or len(value) != 3 or
                    any(type(v) not in (int, float) or not math.isfinite(v) for v in value)):
                raise ValueError('invalid spawn transform')
        blueprint = command.get('blueprint')
        if (not isinstance(blueprint, dict) or set(blueprint) != {'id', 'attributes'} or
                not isinstance(blueprint.get('id'), str) or not blueprint['id']):
            raise ValueError('invalid blueprint')
        attributes = blueprint.get('attributes')
        if (not isinstance(attributes, list) or any(not isinstance(a, dict) or
                set(a) != {'id', 'type', 'value', 'modifiable'} or not isinstance(a.get('id'), str) or
                not a['id'] or not isinstance(a.get('type'), str) or
                not isinstance(a.get('value'), str) or type(a.get('modifiable')) is not bool for a in attributes) or
                len({a['id'] for a in attributes}) != len(attributes)):
            raise ValueError('invalid blueprint attributes')
        chain = command.get('do_after')
        if (not isinstance(chain, list) or len(chain) != 1 or not isinstance(chain[0], dict) or
                set(chain[0]) != {'type', 'actor_id', 'enabled', 'tm_port'} or
                chain[0]['type'] != 'SetAutopilot' or type(chain[0]['actor_id']) is not int or chain[0]['actor_id'] != 0 or
                chain[0]['enabled'] is not True or type(chain[0]['tm_port']) is not int or
                not 0 < chain[0]['tm_port'] <= 65535):
            raise ValueError('unsupported chained command')
        if (not isinstance(response, dict) or set(response) != {'actor_id', 'error'} or
                type(response.get('actor_id')) is not int or response.get('actor_id') != 0 or
                not isinstance(response.get('error'), str) or not response['error']):
            raise ValueError('batch contains success or invalid failure')
    return {'schema': 'benchmark-observed-failed-spawn-batch-v1',
            'source_frame': begin['frame'], 'source_call_id': begin['call_id'],
            'commands': copy.deepcopy(commands), 'expected_responses': copy.deepcopy(responses),
            'replayable_benchmark_journal': False}


def execute_failed_spawn_batch(plan, *, frame, make_spawn, apply_batch):
    """Use caller-owned callbacks; discard the test world on any mismatch."""
    if not isinstance(plan, dict) or plan.get('schema') != 'benchmark-observed-failed-spawn-batch-v1':
        raise ValueError('invalid batch plan')
    checked = project_failed_spawn_batch(
        {'kind': 'batch_rpc_begin', 'call_id': plan.get('source_call_id'), 'thread_id': 1,
         'sequence': 0, 'frame': plan.get('source_frame'), 'do_tick': False, 'commands': plan.get('commands')},
        {'kind': 'batch_rpc_end', 'call_id': plan.get('source_call_id'), 'thread_id': 1,
         'sequence': 1, 'frame': plan.get('source_frame'), 'error': None,
         'responses': plan.get('expected_responses')})
    if checked != plan or not all(callable(value) for value in (frame, make_spawn, apply_batch)):
        raise ValueError('modified batch plan or invalid callbacks')
    before = frame()
    if type(before) is not int:
        raise ValueError('invalid target frame')
    commands = [make_spawn(copy.deepcopy(command)) for command in plan['commands']]
    if frame() != before:
        raise RuntimeError('world advanced during command construction; discard test world')
    responses = apply_batch(commands, False)
    if frame() != before or responses != plan['expected_responses']:
        raise RuntimeError('batch results or frame differ; discard test world')
    return {'source_frame': plan['source_frame'], 'target_frame': before,
            'failed_commands': len(commands), 'training_ready': False}


def build_carla_spawn(command, *, carla, blueprint_library, target_tm_port):
    """Build a spawn from a validated command, remapping the episode-local TM port."""
    from .benchmark_spawn_recipe_trace import _blueprint
    if type(target_tm_port) is not int or not 0 < target_tm_port <= 65535:
        raise ValueError('invalid target traffic manager port')
    expected = command['blueprint']
    blueprint = blueprint_library.find(expected['id'])
    for attribute in expected['attributes']:
        if attribute['modifiable']:
            blueprint.set_attribute(attribute['id'], attribute['value'])
    actual = _blueprint(blueprint)
    if actual != expected:
        raise ValueError('target blueprint attributes differ')
    location, rotation = command['transform']['location'], command['transform']['rotation']
    transform = carla.Transform(carla.Location(x=location[0], y=location[1], z=location[2]),
                                carla.Rotation(pitch=rotation[0], yaw=rotation[1], roll=rotation[2]))
    return carla.command.SpawnActor(blueprint, transform).then(
        carla.command.SetAutopilot(carla.command.FutureActor, True, target_tm_port))
