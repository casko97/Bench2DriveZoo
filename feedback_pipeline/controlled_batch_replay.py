"""Strictly project one observed corrected batch for a controlled replay probe.

This is not a benchmark lifecycle journal or a complete simulator checkpoint.
"""
import copy
import math


def _items(value, name):
    if (not isinstance(value, dict) or value.get('truncated') is not False or
            not isinstance(value.get('items'), list) or type(value.get('count')) is not int or
            value['count'] != len(value['items'])):
        raise ValueError('incomplete ' + name)
    return value['items']


def project(begin, end, allow_autopilot=False):
    if (begin.get('kind') != 'provider_batch_fix_begin' or end.get('kind') != 'provider_batch_fix_end' or
            begin.get('call_id') != end.get('call_id') or begin.get('parent_call_id') != end.get('parent_call_id') or
            begin.get('thread_id') != end.get('thread_id') or begin.get('tick') is not False or
            end.get('method_error') is not None):
        raise ValueError('unsupported batch boundaries')
    commands = _items(begin.get('commands'), 'commands')
    blueprints = _items(begin.get('blueprint_details'), 'blueprints')
    responses = _items(end.get('responses'), 'responses')
    actors = _items(end.get('returned_actors'), 'returned actors')
    registrations = _items(end.get('completed_registrations'), 'registrations')
    if not commands or len(commands) != len(blueprints) or len(commands) != len(responses):
        raise ValueError('batch lengths differ')
    result, successes = [], {}
    for index, (command, blueprint, response) in enumerate(zip(commands, blueprints, responses)):
        if not isinstance(command, dict) or command.get('type') != 'SpawnActor':
            raise ValueError('unsupported command')
        transform = command.get('transform')
        if not isinstance(transform, dict):
            raise ValueError('missing transform')
        for field in ('location', 'rotation'):
            vector = transform.get(field)
            if (not isinstance(vector, list) or len(vector) != 3 or
                    any(type(v) not in (int, float) or not math.isfinite(v) for v in vector)):
                raise ValueError('invalid transform')
        if (not isinstance(blueprint, dict) or not isinstance(blueprint.get('id'), str) or
                not blueprint['id'] or type(blueprint.get('autopilot')) is not bool or
                (blueprint['autopilot'] and not allow_autopilot) or
                type(blueprint.get('traffic_manager_port')) is not int):
            raise ValueError('unsupported blueprint or autopilot')
        attributes = _items(blueprint.get('attributes'), 'attributes')
        names = set()
        for attribute in attributes:
            if (not isinstance(attribute, dict) or not isinstance(attribute.get('id'), str) or
                    not attribute['id'] or attribute['id'] in names or
                    type(attribute.get('is_modifiable')) is not bool):
                raise ValueError('invalid attribute')
            names.add(attribute['id'])
            kind, value = attribute.get('type'), attribute.get('value')
            valid = ((kind == 'Bool' and type(value) is bool) or
                     (kind == 'Int' and type(value) is int) or
                     (kind == 'Float' and type(value) in (float, int) and math.isfinite(value)) or
                     (kind == 'String' and isinstance(value, str)) or
                     (kind == 'RGBColor' and isinstance(value, list) and len(value) == 3 and
                      all(type(v) is int and 0 <= v <= 255 for v in value)))
            if not valid:
                raise ValueError('invalid typed attribute value')
        if (not isinstance(response, dict) or not isinstance(response.get('error'), str) or
                type(response.get('actor_id')) is not int):
            raise ValueError('invalid response')
        if not response['error']:
            ident = response['actor_id']
            if ident <= 0 or ident in successes:
                raise ValueError('invalid successful actor id')
            successes[ident] = index
        result.append({'transform': copy.deepcopy(transform), 'blueprint': copy.deepcopy(blueprint),
                       'expected_error': response['error']})
    ids = [actor.get('id') for actor in actors if isinstance(actor, dict)]
    if len(ids) != len(actors) or len(ids) != len(set(ids)) or set(ids) != set(successes):
        raise ValueError('successes do not match returned actors')
    if registrations != [{'actor_id': actor_id, 'command_index': successes[actor_id]} for actor_id in ids]:
        raise ValueError('registration mapping mismatch')
    return {'scope': 'controlled batch projection', 'replayable_benchmark_journal': False,
            'commands': result}


def attribute_text(attribute):
    kind, value = attribute['type'], attribute['value']
    if kind == 'Bool':
        return 'true' if value else 'false'
    if kind == 'RGBColor':
        return ','.join(str(v) for v in value)
    return str(value)
