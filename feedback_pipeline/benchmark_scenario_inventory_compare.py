"""Compare sampled scenario tree observations without certifying full state."""
import math


def _index(inventory):
    if not isinstance(inventory, dict) or inventory.get('schema') != 'feedback-scenario-tree-inventory-v1':
        raise ValueError('unsupported scenario inventory')
    if not isinstance(inventory.get('nodes'), list):
        raise ValueError('scenario inventory nodes missing')
    result = {}
    for node in inventory['nodes']:
        path = node.get('path')
        if not isinstance(path, list) or any(type(i) is not int or i < 0 for i in path):
            raise ValueError('invalid scenario tree path')
        if not isinstance(node.get('name'), str) or not isinstance(node.get('type'), str) or not isinstance(node.get('status'), str) or type(node.get('child_count')) is not int:
            raise ValueError('invalid scenario tree node metadata')
        path = tuple(path)
        if path in result:
            raise ValueError('duplicate scenario tree path')
        result[path] = node
    return result


def _differences(a, b, path, output, tolerance):
    if len(output) >= 100:
        return
    if isinstance(a, bool) or isinstance(b, bool):
        if type(a) is not type(b) or a != b:
            output.append({'field': path, 'source': a, 'target': b})
    elif isinstance(a, (int, float)) and isinstance(b, (int, float)):
        if not math.isfinite(a) or not math.isfinite(b) or abs(a-b) > tolerance:
            output.append({'field': path, 'source': a, 'target': b})
    elif isinstance(a, dict) and isinstance(b, dict):
        for key in sorted(set(a) | set(b)):
            if key not in a or key not in b:
                output.append({'field': path + '.' + key, 'source_present': key in a, 'target_present': key in b})
            else:
                _differences(a[key], b[key], path + '.' + key, output, tolerance)
            if len(output) >= 100:
                return
    elif isinstance(a, list) and isinstance(b, list):
        if len(a) != len(b):
            output.append({'field': path + '.length', 'source': len(a), 'target': len(b)})
        for i, (x, y) in enumerate(zip(a, b)):
            _differences(x, y, '{}[{}]'.format(path, i), output, tolerance)
            if len(output) >= 100:
                return
    elif type(a) is not type(b) or a != b:
        output.append({'field': path, 'source': a, 'target': b})


def compare_scenario_inventories(source, target, *, tolerance=1e-6):
    if isinstance(tolerance, bool) or not isinstance(tolerance, (int, float)) or not math.isfinite(tolerance) or tolerance < 0:
        raise ValueError('invalid state tolerance')
    left, right = _index(source), _index(target)
    differences, unobserved, observed, partial = [], [], [], []
    for label, item in (('source', source), ('target', target)):
        if item.get('truncated') or item.get('errors') or not item.get('same_frame') or not item.get('matches_candidate_frame'):
            differences.append({'field': label + '.inventory_integrity', 'value': {
                key: item.get(key) for key in ('truncated', 'errors', 'same_frame', 'matches_candidate_frame')}})
    for path in sorted(set(left) | set(right)):
        a, b = left.get(path), right.get(path)
        label = 'node' + str(list(path))
        if a is None or b is None:
            differences.append({'field': label, 'source_present': a is not None, 'target_present': b is not None})
            continue
        for key in ('name', 'type', 'status', 'child_count'):
            _differences(a.get(key), b.get(key), label + '.' + key, differences, tolerance)
        sa, sb = a.get('state_observation'), b.get('state_observation')
        if isinstance(sa, dict) and isinstance(sb, dict) and sa.get('status') == sb.get('status') == 'observed':
            if not isinstance(sa.get('state'), dict) or not isinstance(sb.get('state'), dict):
                raise ValueError('observed scenario node state is missing')
            observed.append(list(path))
            _differences(sa.get('state'), sb.get('state'), label + '.state', differences, tolerance)
        else:
            status_a = sa.get('status') if isinstance(sa, dict) else None
            status_b = sb.get('status') if isinstance(sb, dict) else None
            if status_a != status_b and (status_a in ('observed', 'partial') or status_b in ('observed', 'partial')):
                differences.append({'field': label + '.state_observation_status', 'source': status_a, 'target': status_b})
            if isinstance(sa, dict) and isinstance(sb, dict) and sa.get('status') == sb.get('status') == 'partial':
                if not isinstance(sa.get('state'), dict) or not isinstance(sb.get('state'), dict):
                    raise ValueError('partial scenario node state is missing')
                partial.append(list(path))
                _differences(sa['state'], sb['state'], label + '.partial_state', differences, tolerance)
            unobserved.append({'path': list(path), 'type': a.get('type'),
                               'source': sa.get('status') if isinstance(sa, dict) else None,
                               'target': sb.get('status') if isinstance(sb, dict) else None})
    ca, cb = source.get('blocked_timeout_observation'), target.get('blocked_timeout_observation')
    coupled = isinstance(ca, dict) and isinstance(cb, dict) and ca.get('status') == cb.get('status') == 'observed'
    if coupled:
        if not isinstance(ca.get('state'), dict) or not isinstance(cb.get('state'), dict):
            raise ValueError('observed coupled state is missing')
        _differences(ca.get('timeout_path'), cb.get('timeout_path'), 'blocked_timeout.timeout_path', differences, tolerance)
        _differences(ca.get('blocked_test_path'), cb.get('blocked_test_path'), 'blocked_timeout.blocked_test_path', differences, tolerance)
        _differences(ca.get('state'), cb.get('state'), 'blocked_timeout.state', differences, tolerance)
    return {'scope': 'sampled tree topology and selected controlled fields; not complete scenario validation',
            'compared_fields_match': not differences,
            'observed_fields_match': not differences and coupled, 'differences': differences[:100],
            'differences_truncated': len(differences) >= 100, 'observed_node_paths': observed,
            'unobserved_nodes': unobserved, 'partially_observed_node_paths': partial,
            'coupled_blocked_timeout_observed': coupled,
            'scenario_state_validated': False, 'numeric_tolerance': tolerance,
            'limitations': ['scenario worker and tree are not locked', 'unobserved nodes and hidden state remain unchecked',
                            'matching sampled observations do not prove a restorable benchmark state']}
