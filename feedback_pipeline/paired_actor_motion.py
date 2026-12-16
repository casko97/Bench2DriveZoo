"""Compare mapped dynamic actor observations without assuming identical IDs."""
import math


def state_errors(a, b):
    rotation_a, rotation_b = a['transform']['rotation'], b['rotation']
    return {'position_m': math.dist(a['transform']['location'], b['location']),
            'rotation_deg': max(abs((x-y+180) % 360-180) for x, y in zip(rotation_a, rotation_b)),
            'velocity_mps': math.dist(a['velocity'], b['velocity']),
            'angular_velocity_degps': math.dist(a['angular_velocity'], b['angular_velocity']),
            'acceleration_mps2': math.dist(a['acceleration'], b['acceleration'])}


def compare_motion(source, target, mapping):
    def select(rows, ego):
        result = {}
        for actor in rows:
            if actor['id'] == ego or not actor['type'].startswith(('vehicle.', 'walker.pedestrian.')):
                continue
            if actor['id'] in result:
                raise ValueError('duplicate actor id')
            result[actor['id']] = actor
        return result

    left = select(source['actors'], source['ego_id'])
    right = select(target['actors'], target['ego_id'])
    if len(set(mapping.values())) != len(mapping):
        raise ValueError('actor mapping is not one-to-one')
    rows = []
    for source_id, target_id in mapping.items():
        if source_id not in left or target_id not in right:
            continue
        a, b = left[source_id], right[target_id]
        if (a['type'], a['role']) != (b['type'], b['role']):
            raise ValueError('mapped actor type or role differs')
        rows.append({'source_id': source_id, 'target_id': target_id, **state_errors(a, b)})
    return {'matched': rows, 'unmatched_source': sorted(set(left) - {r['source_id'] for r in rows}),
            'unmatched_target': sorted(set(right) - {r['target_id'] for r in rows})}
