"""Coordinate partial crossing restoration in a disposable, paused world.

Failure can leave the target partly modified; discard the entire target world.
This is not a simulator checkpoint or a production rollout authorization.
"""
import math

from .background_candidate_restore import restore_background_candidate, resume_running_background
from .crossing_blackboard_restore import restore_crossing_requests
from .crossing_sequence_restore import (bind_crossing_world_observation, resume_crossing_outer_sequence,
                                        resume_crossing_sequence)
from .walker_behavior_restore import restore_running_walker


def restore_crossing_candidate(selected, *, board, world_map, background, actor_mapping,
                               source_class, numpy, outer, inner, walker, target_game_time,
                               location_factory, control_factory, source_world):
    """Restore selected components after separately restoring physics and actor control.

    Caller must own the tick and scenario worker, set up a disposable world,
    recreate actors and native physics, and discard that world on any error.
    Parent parallel nodes, background hidden state, TM and criteria are omitted.
    """
    if not isinstance(selected, dict) or selected.get('training_ready') is not False:
        raise ValueError('expected unaccepted selected crossing components')
    binding = bind_crossing_world_observation(selected, source_world)
    state = selected['walker']['state']
    source_id = state['actor_id']
    if (type(source_id) is not int or actor_mapping.get(source_id) is not walker or
            getattr(walker, 'is_alive', False) is not True):
        raise ValueError('walker mapping is invalid')
    saved = state['control']
    control = walker.get_control()
    direction = saved['direction']
    actual = [float(control.speed)] + [float(getattr(control.direction, axis)) for axis in ('x', 'y', 'z')]
    if (not isinstance(direction, list) or len(direction) != 3 or
            any(type(x) not in (int, float) or not math.isfinite(x) for x in direction) or
            type(saved.get('speed')) not in (int, float) or not math.isfinite(saved['speed']) or
            any(not math.isfinite(x) for x in actual) or
            type(saved.get('jump')) is not bool or bool(control.jump) != saved['jump'] or
            abs(float(control.speed) - saved['speed']) > 1e-5 or
            any(abs(float(getattr(control.direction, axis)) - value) > 1e-5
                for axis, value in zip(('x', 'y', 'z'), direction))):
        raise ValueError('walker control has not been restored')
    if (type(target_game_time) not in (int, float) or not math.isfinite(target_game_time) or
            inner is not outer.children[1] or
            inner.children[4]._actor is not walker):
        raise ValueError('target crossing tree or clock is invalid')
    try:
        background_result = restore_background_candidate(background, selected['background'], actor_mapping,
                                                         source_class, numpy)
        background_lifecycle = resume_running_background(background)
        request_result = restore_crossing_requests(board, selected['background_requests'], world_map)
        walker_result = restore_running_walker(inner.children[4], state,
            source_game_time=selected['walker']['source_game_time'], target_game_time=target_game_time,
            source_actor_id=source_id, target_actor=walker, location_factory=location_factory,
            control_factory=control_factory)
        inner_result = resume_crossing_sequence(inner, selected['inner_children'], inner.children[4])
        outer_result = resume_crossing_outer_sequence(outer, selected['outer_children'], inner)
    except Exception as exc:
        raise RuntimeError('partial crossing restore failed; discard the disposable world') from exc
    return {'training_ready': False, 'source_world_binding': binding, 'background': background_result,
            'background_lifecycle': background_lifecycle, 'requests': request_result,
            'walker': walker_result, 'inner': inner_result, 'outer': outer_result,
            'limitations': ['no independent native physics validation', 'parent parallel and criteria not restored',
                            'TM and unobserved background state not restored', 'worker ownership is caller responsibility']}
