"""Experimental state transfer for one running walker KeepVelocity node.

This does not restore actor physics, provider caches, the tree, or a scenario.
The caller owns actor mapping, world synchronization and the game clocks.
"""
import hashlib
import inspect
import math

from .scenario_tree_state_observation import _observe_benchmark_partial

NODE_TYPE = 'srunner.scenariomanager.scenarioatomics.atomic_behaviors.KeepVelocity'
NODE_SOURCE_SHA256 = '7825c6e90d59bc3bb3eb5612b39f1d666a53a5b55c079ea78d9b68ea1bc2c09d'


def select_running_walker_state(inventory, actor_id, candidate_frame):
    """Select a same-frame diagnostic observation; not an atomic checkpoint."""
    if (type(actor_id) is not int or type(candidate_frame) is not int or
            inventory.get('schema') != 'feedback-scenario-tree-inventory-v1' or
            inventory.get('start_frame') != candidate_frame or inventory.get('end_frame') != candidate_frame or
            inventory.get('same_frame') is not True or inventory.get('truncated') or inventory.get('errors')):
        raise ValueError('scenario inventory is not usable at candidate frame')
    clock = inventory.get('scenario_game_time', {})
    seconds = clock.get('seconds')
    if (clock.get('status') != 'observed' or type(seconds) not in (int, float) or
            not math.isfinite(seconds) or seconds < 0):
        raise ValueError('ScenarioRunner clock observation unavailable')
    nodes = [n for n in inventory.get('nodes', []) if n.get('type') == NODE_TYPE and
             n.get('status') == 'RUNNING' and n.get('state_observation', {}).get('status') == 'partial' and
             n.get('state_observation', {}).get('state', {}).get('actor_id') == actor_id]
    if len(nodes) != 1:
        raise ValueError('expected one running walker node for actor')
    return {'state': nodes[0]['state_observation']['state'], 'source_game_time': float(seconds),
            'source_frame': candidate_frame, 'path': nodes[0].get('path'),
            'scope': 'same-frame observations only; no atomicity or complete checkpoint guarantee'}


def _check_supported(node):
    cls = type(node)
    if '{}.{}'.format(cls.__module__, cls.__qualname__) != NODE_TYPE:
        raise ValueError('unsupported KeepVelocity type')
    try:
        digest = hashlib.sha256(inspect.getsource(cls).rstrip('\n').encode()).hexdigest()
    except (OSError, TypeError) as exc:
        raise ValueError('KeepVelocity source unavailable') from exc
    if digest != NODE_SOURCE_SHA256:
        raise ValueError('unsupported KeepVelocity implementation')


def restore_running_walker(node, state, *, source_game_time, target_game_time,
                           source_actor_id, target_actor, location_factory, control_factory):
    import py_trees
    _check_supported(node)
    if node.status != py_trees.common.Status.INVALID:
        raise ValueError('target must be a fresh KeepVelocity node')
    if node._actor is not target_actor or getattr(target_actor, 'is_alive', False) is not True:
        raise ValueError('target actor mapping is invalid')
    if node._distance != 0 or node._location is not None or node._start_time != 0:
        raise ValueError('target node was already initialized')
    if not isinstance(state, dict) or state.get('actor_id') != source_actor_id or type(source_actor_id) is not int:
        raise ValueError('source actor mapping is invalid')
    current = _observe_benchmark_partial(node, 'walker_keep_velocity')
    keys = ('target_velocity', 'forced_speed', 'duration', 'target_distance')
    if any(state.get(key) != current[key] for key in keys):
        raise ValueError('walker behavior configuration differs')
    for value in (source_game_time, target_game_time, state.get('start_time'), state.get('distance')):
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError('invalid walker behavior timing or distance')
    elapsed = source_game_time - state['start_time']
    if elapsed < 0 or state['distance'] < 0:
        raise ValueError('invalid elapsed time or distance')
    if ((state['duration'] != 'unbounded' and elapsed > state['duration']) or
            (state['target_distance'] != 'unbounded' and state['distance'] > state['target_distance'])):
        raise ValueError('running walker has exceeded its termination limits')
    position, control = state.get('previous_location'), state.get('control')
    if not isinstance(position, list) or len(position) != 3 or not isinstance(control, dict):
        raise ValueError('missing running walker state')
    direction = control.get('direction')
    values = position + (direction if isinstance(direction, list) else []) + [control.get('speed')]
    if (not isinstance(direction, list) or len(direction) != 3 or type(control.get('jump')) is not bool or
            any(type(v) not in (int, float) or not math.isfinite(v) for v in values)):
        raise ValueError('invalid walker location or control')
    location = location_factory(*position)
    restored_control = control_factory(direction, control['speed'], control['jump'])
    node._distance = float(state['distance'])
    node._start_time = float(target_game_time - elapsed)
    node._location = location
    node._control = restored_control
    node.status = py_trees.common.Status.RUNNING
    return {'elapsed_seconds': elapsed, 'source_actor_id': source_actor_id,
            'target_actor_id': target_actor.id, 'scope': 'node fields only; actor control is not applied'}
