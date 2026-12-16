"""Narrow experiment for a synchronous ego spawn that advances one frame.

This is not a benchmark replay journal. The caller must exclusively own ticks,
the world and provider, and must validate the rest of the episode separately.
"""
import copy
import math


def project_ego_spawn(records):
    """Project one fully paired, non-random hero spawn from observed trace rows."""
    begins = [r for r in records if r.get('kind') == 'spawn_recipe_begin' and
              isinstance(r.get('request'), dict) and r['request'].get('rolename') == 'hero']
    if len(begins) != 1:
        raise ValueError('expected one observed hero spawn')
    begin = begins[0]
    call_id = begin.get('call_id')
    if type(call_id) is not int:
        raise ValueError('invalid spawn call id')
    blueprints = [r for r in records if r.get('kind') == 'spawn_blueprint_resolved' and r.get('call_id') == call_id]
    ends = [r for r in records if r.get('kind') == 'spawn_recipe_end' and r.get('call_id') == call_id]
    if len(blueprints) != 1 or len(ends) != 1:
        raise ValueError('spawn blueprint or result is missing or ambiguous')
    blueprint, end = blueprints[0], ends[0]
    if any(type(r.get(k)) is not int for r in (begin, blueprint, end) for k in ('frame', 'sequence')):
        raise ValueError('unframed spawn evidence')
    if not (begin['sequence'] < blueprint['sequence'] < end['sequence'] and
            begin['frame'] == blueprint['frame'] and end['frame'] == begin['frame'] + 1):
        raise ValueError('unsupported spawn frame or order')
    req, bp, actor = begin['request'], blueprint.get('blueprint'), end.get('actor')
    if (req.get('tick') is not True or req.get('random_location') is not False or
            req.get('autopilot') is not False or end.get('error') is not None or
            not isinstance(bp, dict) or not isinstance(actor, dict) or type(actor.get('id')) is not int or
            not isinstance(req.get('model'), str) or not req['model'].startswith('vehicle.') or
            bp.get('id') != req['model'] or actor.get('type') != bp['id']):
        raise ValueError('unsupported ego spawn request or result')
    point = req.get('spawn_point')
    if not isinstance(point, dict) or set(point) != {'location', 'rotation'}:
        raise ValueError('invalid spawn transform')
    for key in ('location', 'rotation'):
        values = point[key]
        if not isinstance(values, list) or len(values) != 3 or any(
                type(v) not in (int, float) or not math.isfinite(v) for v in values):
            raise ValueError('invalid spawn transform')
    attrs = bp.get('attributes')
    if (not isinstance(attrs, list) or any(not isinstance(a, dict) or not isinstance(a.get('id'), str) or
            not isinstance(a.get('value'), str) or type(a.get('modifiable')) is not bool for a in attrs) or
            len({a['id'] for a in attrs}) != len(attrs)):
        raise ValueError('invalid observed blueprint attributes')
    if {a['id']: a['value'] for a in attrs}.get('role_name') != 'hero':
        raise ValueError('blueprint role differs')
    if not isinstance(actor.get('attributes'), dict) or actor['attributes'].get('role_name') != 'hero':
        raise ValueError('returned actor role differs')
    if any(actor['attributes'].get(a['id']) != a['value'] for a in attrs):
        raise ValueError('returned actor attributes differ from blueprint')
    return {'schema': 'controlled-ticking-ego-spawn-v1', 'request': copy.deepcopy(req),
            'blueprint': copy.deepcopy(bp), 'source_actor_id': actor['id'],
            'source_begin_frame': begin['frame'], 'source_end_frame': end['frame'],
            'scope': 'observed wrapper interval; not an atomic mutation or replayable benchmark journal'}


def execute_ego_spawn(plan, *, frame, prepare_blueprint, spawn_raw, tick, register):
    """Execute a prevalidated controlled spawn in provider order.

    The callbacks are owned by the caller. `prepare_blueprint` returns the
    observed blueprint description and an opaque prepared object. `spawn_raw`
    returns an actor or None. `register` must register the actor after the
    tick. A failure after spawn is not rolled back; discard the test world.
    """
    if (not isinstance(plan, dict) or plan.get('schema') != 'controlled-ticking-ego-spawn-v1' or
            not all(callable(x) for x in (frame, prepare_blueprint, spawn_raw, tick, register))):
        raise ValueError('invalid controlled spawn plan or callbacks')
    # Revalidate externally supplied plans before performing any mutation.
    checked = project_ego_spawn([
        {'kind': 'spawn_recipe_begin', 'call_id': 0, 'frame': plan.get('source_begin_frame'),
         'sequence': 0, 'request': plan.get('request')},
        {'kind': 'spawn_blueprint_resolved', 'call_id': 0, 'frame': plan.get('source_begin_frame'),
         'sequence': 1, 'blueprint': plan.get('blueprint')},
        {'kind': 'spawn_recipe_end', 'call_id': 0, 'frame': plan.get('source_end_frame'),
         'sequence': 2, 'error': None, 'actor': {'id': plan.get('source_actor_id'),
             'type': plan.get('blueprint', {}).get('id') if isinstance(plan.get('blueprint'), dict) else None,
             'attributes': {a['id']: a['value'] for a in plan.get('blueprint', {}).get('attributes', [])
                            if isinstance(a, dict) and 'id' in a and 'value' in a}
                            if isinstance(plan.get('blueprint'), dict) else {}}},
    ])
    if checked != plan:
        raise ValueError('controlled spawn plan differs from validated projection')
    before = frame()
    if type(before) is not int:
        raise ValueError('invalid target frame')
    description, prepared = prepare_blueprint(copy.deepcopy(plan['blueprint']))
    if description != plan['blueprint'] or frame() != before:
        raise ValueError('blueprint differs or world advanced before spawn')
    point = copy.deepcopy(plan['request']['spawn_point'])
    point['location'][2] += .2  # Benchmark provider lifts non-prop spawn points.
    actor = spawn_raw(prepared, point)
    if actor is None:
        raise RuntimeError('spawn failed; no tick or registration performed')
    actual_attrs = getattr(actor, 'attributes', None)
    if (type(getattr(actor, 'id', None)) is not int or getattr(actor, 'type_id', None) != plan['blueprint']['id'] or
            not isinstance(actual_attrs, dict) or
            any(actual_attrs.get(a['id']) != a['value'] for a in plan['blueprint']['attributes'])):
        raise RuntimeError('spawned actor differs from blueprint; discard test world')
    if frame() != before:
        raise RuntimeError('world advanced during raw spawn; discard test world')
    tick()
    after = frame()
    if after != before + 1:
        raise RuntimeError('unexpected tick advancement; discard test world')
    register(actor, copy.deepcopy(plan['request']['spawn_point']))
    if frame() != after:
        raise RuntimeError('world advanced during registration; discard test world')
    return {'source_actor_id': plan['source_actor_id'], 'target_actor_id': actor.id,
            'target_before_frame': before, 'target_after_frame': after,
            'training_ready': False, 'scope': 'controlled spawn ordering only'}
