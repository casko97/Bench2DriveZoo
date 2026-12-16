"""Conservative sampled vehicle association for a recorded-control diagnostic."""
import math


def compare_sample(source, target, mapping, max_association_distance=2.0):
    """Keep prior identities and associate only mutually unambiguous nearby vehicles."""
    left = {a['id']: a for a in source if a['type'].startswith(('vehicle.', 'walker.pedestrian.'))}
    right = {a['id']: a for a in target if a['type'].startswith(('vehicle.', 'walker.pedestrian.'))}
    if len(set(mapping.values())) != len(mapping):
        raise ValueError('actor mapping is not one-to-one')
    def location(a):
        return a['transform']['location'] if 'transform' in a else a['location']
    available_left = set(left) - set(mapping)
    available_right = set(right) - set(mapping.values())
    candidates = {}
    for ident in available_left:
        a = left[ident]
        candidates[ident] = [other for other in available_right if a['type'] == right[other]['type']
                             and a.get('role', '') == right[other].get('role', '')
                             and math.dist(location(a), location(right[other])) <= max_association_distance]
    for ident, matches in candidates.items():
        if len(matches) == 1 and sum(matches[0] in others for others in candidates.values()) == 1:
            mapping[ident] = matches[0]
    pairs = []
    for ident, other in mapping.items():
        if ident not in left or other not in right:
            continue
        a, b = left[ident], right[other]
        if (a['type'], a.get('role', '')) != (b['type'], b.get('role', '')):
            raise ValueError('mapped actor type or role changed')
        pair = {'source_id': ident, 'target_id': other,
                'position_m': math.dist(location(a), location(b)),
                'velocity_mps': math.dist(a['velocity'], b['velocity'])}
        rotation_a = a.get('transform', a).get('rotation')
        rotation_b = b.get('transform', b).get('rotation')
        if rotation_a is not None and rotation_b is not None:
            pair['rotation_deg'] = max(abs((x-y+180) % 360-180) for x, y in zip(rotation_a, rotation_b))
        for field, output in (('angular_velocity', 'angular_velocity_degps'),
                              ('acceleration', 'acceleration_mps2')):
            if field in a and field in b:
                pair[output] = math.dist(a[field], b[field])
        pairs.append(pair)
    return {'pairs': pairs, 'unmatched_source': sorted(set(left) - {p['source_id'] for p in pairs}),
            'unmatched_target': sorted(set(right) - {p['target_id'] for p in pairs})}
