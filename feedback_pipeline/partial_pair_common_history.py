"""Diagnostic physical comparison of a partial pair up to its handoff."""
import math


def xyz(value):
    return [value[k] for k in ('x', 'y', 'z')]


def rotation(value):
    return [value[k] for k in ('pitch', 'yaw', 'roll')]


def errors(original, target):
    result = {}
    for source_key, target_key, output_key in (
            ('location', 'location', 'position_m'), ('velocity_mps', 'velocity', 'velocity_mps'),
            ('angular_velocity_degps', 'angular_velocity', 'angular_velocity_degps'),
            ('acceleration_mps2', 'acceleration', 'acceleration_mps2')):
        result[output_key] = math.dist(xyz(original[source_key]), target[target_key])
    result['rotation_deg'] = max(abs((a-b+180) % 360-180) for a, b in
                                 zip(rotation(original['rotation_degrees']), target['rotation']))
    return result


def compare_sample(sample, radius, target_ego_id):
    source, target = sample['original'], sample['reconstructed']
    source_ego, target_ego = source['ego_state'], target['ego_state']
    source_actors = {a['id']: a for a in source['actor_states']}
    target_actors = {a['id']: a for a in target['actor_states']}
    if len(source_actors) != len(source['actor_states']) or len(target_actors) != len(target['actor_states']):
        raise ValueError('duplicate actor id')
    pairs = {a['source_id']: a['target_id'] for a in target['mapped_actors']}
    if len(pairs) != len(target['mapped_actors']) or len(set(pairs.values())) != len(pairs):
        raise ValueError('ambiguous actor mapping')
    dynamic = lambda a: a['type'].startswith(('vehicle.', 'walker.pedestrian.'))
    left = {ident: actor for ident, actor in source_actors.items() if dynamic(actor) and
            math.dist(xyz(actor['location']), xyz(source_ego['location'])) <= radius}
    right = {ident: actor for ident, actor in target_actors.items() if ident != target_ego_id and
             dynamic(actor) and math.dist(actor['location'], target_ego['location']) <= radius}
    matched, missing_source, used = [], [], set()
    for source_id, a in left.items():
        ident = pairs.get(source_id)
        b = right.get(ident)
        if b is None:
            missing_source.append(source_id)
        else:
            used.add(ident)
            matched.append({'source_id': source_id, 'target_id': ident,
                            'type_match': a['type'] == b['type'], **errors(a, b)})
    return {'relative_time_seconds': sample['relative_time_seconds'], 'source_frame': sample['original_source_frame'],
            'ego_errors': errors(source_ego, target_ego), 'actors': matched,
            'unmatched_source': sorted(missing_source), 'unmatched_target': sorted(set(right) - used)}
