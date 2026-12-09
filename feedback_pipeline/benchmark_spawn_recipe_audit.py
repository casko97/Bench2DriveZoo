"""Audit paired spawn observations without certifying replay or RPC coverage."""
from collections import defaultdict


def audit_spawn_recipes(records):
    groups = defaultdict(lambda: {'begin': [], 'blueprint': [], 'end': []})
    batch_blueprints = []
    for row in records:
        kind = row.get('kind')
        if kind in ('spawn_recipe_begin', 'spawn_recipe_end'):
            groups[row.get('call_id')]['begin' if kind.endswith('begin') else 'end'].append(row)
        elif kind == 'spawn_blueprint_resolved':
            if row.get('call_id') is None:
                batch_blueprints.append(row)
            else:
                groups[row['call_id']]['blueprint'].append(row)
    results = []
    for call_id, rows in groups.items():
        item = {'call_id': call_id, 'begin_count': len(rows['begin']),
                'blueprint_count': len(rows['blueprint']), 'end_count': len(rows['end'])}
        if len(rows['begin']) == len(rows['blueprint']) == len(rows['end']) == 1:
            begin, blueprint, end = rows['begin'][0], rows['blueprint'][0], rows['end'][0]
            request, resolved, actor = begin.get('request'), blueprint.get('blueprint'), end.get('actor')
            item.update(start_frame=begin.get('frame'), end_frame=end.get('frame'), request=request,
                        blueprint_id=resolved.get('id') if isinstance(resolved, dict) else None,
                        actor_id=actor.get('id') if isinstance(actor, dict) else None,
                        error=end.get('error'))
            if isinstance(resolved, dict) and isinstance(actor, dict):
                observed = {a['id']: a['value'] for a in resolved.get('attributes', [])}
                actual = actor.get('attributes', {})
                item['attribute_differences'] = {key: [observed[key], actual.get(key)] for key in observed
                                                 if actual.get(key) != observed[key]}
                item['actor_type_matches_blueprint'] = actor.get('type') == resolved.get('id')
        results.append(item)
    paired = all(r['begin_count'] == r['blueprint_count'] == r['end_count'] == 1 for r in results)
    return {'scope': 'provider observations only; no proof of RPC ordering or complete lifecycle coverage',
            'single_spawn_calls': len(results), 'all_single_spawns_paired': paired,
            'single_spawn_results': sorted(results, key=lambda x: (x['call_id'] is None, x['call_id'])),
            'batch_or_other_blueprints': len(batch_blueprints),
            'batch_or_other_blueprints_without_provider_parent': sum(x.get('provider_call_id') is None for x in batch_blueprints),
            'trace_errors': sum(row.get('kind') == 'trace_error' for row in records)}
