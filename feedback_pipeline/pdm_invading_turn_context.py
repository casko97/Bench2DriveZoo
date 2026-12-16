"""Translate one pinned Bench2Drive InvadingTurn into Garage context.

This is a handoff snapshot helper, not scenario lifecycle synchronization or
authorization for takeover. The caller must stabilize the scenario worker.
"""
import hashlib
import math
import copy
from pathlib import Path
import sys

BENCHMARK_SOURCE_SHA256 = 'f2a685089d3de66dad4579b97db634de95ad32a36f8e09ad0aad46d9a82d8fe3'
GARAGE_SOURCE_SHA256 = '3b8519f07e20ec837e899bce1636bd62aedf0d9ca8f0113bc94c0fc7038cf4bb'


def _actor_ref(actor):
    ident = getattr(actor, 'id', None)
    typ = getattr(actor, 'type_id', None)
    if type(ident) is not int or ident < 0 or not isinstance(typ, str) or not typ.startswith('static.prop.'):
        raise ValueError('invalid InvadingTurn cone')
    if getattr(actor, 'is_alive', None) is not True:
        raise ValueError('InvadingTurn cone is not alive')
    return {'id': ident, 'type': typ}


def project_invading_turn(scenario, benchmark_source, garage_source):
    benchmark_source, garage_source = Path(benchmark_source), Path(garage_source)
    if hashlib.sha256(benchmark_source.read_bytes()).hexdigest() != BENCHMARK_SOURCE_SHA256:
        raise ValueError('unrecognized benchmark InvadingTurn source')
    if hashlib.sha256(garage_source.read_bytes()).hexdigest() != GARAGE_SOURCE_SHA256:
        raise ValueError('unrecognized Garage InvadingTurn source')
    cls = type(scenario)
    loaded = getattr(sys.modules.get(cls.__module__), '__file__', None)
    if (cls.__name__ != 'InvadingTurn' or cls.__module__ not in ('invading_turn', 'srunner.scenarios.invading_turn') or
            not loaded or Path(loaded).resolve() != benchmark_source.resolve() or
            getattr(getattr(scenario, 'config', None), 'type', None) != 'InvadingTurn'):
        raise ValueError('unsupported scenario identity')
    actors = list(scenario.other_actors)
    if not actors:
        raise ValueError('InvadingTurn has no cones')
    refs = [_actor_ref(actor) for actor in actors]
    if len({r['id'] for r in refs}) != len(refs):
        raise ValueError('duplicate cone actor')
    offset = scenario._true_offset
    if type(offset) not in (int, float) or not math.isfinite(offset):
        raise ValueError('invalid InvadingTurn offset')
    # Garage's pinned scenario appends the last cone first and first cone last.
    return {'schema': 'feedback-pdm-invading-turn-context-v1', 'training_ready': False,
            'scenario_type': 'InvadingTurn', 'first_cone': refs[-1], 'last_cone': refs[0],
            'offset': float(offset), 'benchmark_source_sha256': BENCHMARK_SOURCE_SHA256,
            'garage_source_sha256': GARAGE_SOURCE_SHA256,
            'limitations': ['projection is a snapshot and requires synchronized scenario lifecycle',
                            'actor IDs must be mapped when moving between episodes',
                            'no scenario or PDM takeover acceptance is implied']}


def _validate_descriptor(descriptor):
    if (not isinstance(descriptor, dict) or descriptor.get('schema') != 'feedback-pdm-invading-turn-context-v1' or
            descriptor.get('training_ready') is not False or descriptor.get('scenario_type') != 'InvadingTurn' or
            descriptor.get('benchmark_source_sha256') != BENCHMARK_SOURCE_SHA256 or
            descriptor.get('garage_source_sha256') != GARAGE_SOURCE_SHA256):
        raise ValueError('unsupported InvadingTurn descriptor')
    offset = descriptor.get('offset')
    if type(offset) not in (int, float) or not math.isfinite(offset):
        raise ValueError('invalid InvadingTurn offset')
    for key in ('first_cone', 'last_cone'):
        ref = descriptor.get(key)
        if (not isinstance(ref, dict) or set(ref) != {'id', 'type'} or type(ref['id']) is not int or
                ref['id'] < 0 or not isinstance(ref['type'], str) or not ref['type'].startswith('static.prop.')):
            raise ValueError('invalid cone reference')
    return float(offset)


def remap_invading_turn(descriptor, actor_ids):
    _validate_descriptor(descriptor)
    if not isinstance(actor_ids, dict) or any(type(a) is not int or a < 0 or type(b) is not int or b < 0
                                               for a, b in actor_ids.items()):
        raise ValueError('invalid actor mapping')
    if len(set(actor_ids.values())) != len(actor_ids):
        raise ValueError('actor mapping must be one-to-one')
    result = copy.deepcopy(descriptor)
    for key in ('first_cone', 'last_cone'):
        source_id = descriptor[key]['id']
        if source_id not in actor_ids:
            raise ValueError('missing mapped InvadingTurn cone')
        result[key]['id'] = actor_ids[source_id]
    return result


def resolve_invading_turn(descriptor, world):
    offset = _validate_descriptor(descriptor)
    actors = []
    for key in ('first_cone', 'last_cone'):
        ref = descriptor[key]
        actor = world.get_actor(ref['id'])
        if actor is None or _actor_ref(actor) != ref:
            raise ValueError('InvadingTurn cone missing or changed')
        actors.append(actor)
    return ('InvadingTurn', [actors[0], actors[1], offset])
