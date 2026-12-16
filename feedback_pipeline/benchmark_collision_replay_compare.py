"""Compare observed benchmark collision events using audited frame mappings."""
import math


def _collision(event):
    if not isinstance(event, dict):
        raise ValueError('invalid event row')
    if not str(event.get('type', '')).startswith('COLLISION_'):
        return None
    if type(event.get('frame')) is not int or event.get('change') not in ('created', 'updated'):
        raise ValueError('collision has invalid frame or change')
    details = event.get('details')
    if not isinstance(details, dict):
        raise ValueError('collision details missing')
    actor, location = details.get('other_actor'), details.get('location')
    if not isinstance(actor, dict) or not isinstance(actor.get('type_id'), str) or not actor['type_id']:
        raise ValueError('collision actor type missing')
    if not isinstance(location, dict) or any(type(location.get(k)) not in (int, float) or
            not math.isfinite(location[k]) for k in ('x', 'y', 'z')):
        raise ValueError('collision location missing')
    return {'frame': event['frame'], 'change': event['change'], 'type': event['type'],
            'actor_type': actor['type_id'], 'actor_id': actor.get('id'),
            'location': [location[k] for k in ('x', 'y', 'z')]}


def compare_collision_events(source, target, markers, *, location_tolerance_m=0.1):
    """Report observed events within the mapped interval; does not certify completeness."""
    if (type(location_tolerance_m) not in (int, float) or not math.isfinite(location_tolerance_m)
            or location_tolerance_m < 0):
        raise ValueError('invalid location tolerance')
    if not markers:
        raise ValueError('empty replay mapping')
    mapping = {}
    for row in markers:
        sf, tf = row.get('source_frame'), row.get('frame')
        if type(sf) is not int or type(tf) is not int or sf in mapping or tf in mapping.values():
            raise ValueError('invalid or ambiguous replay mapping')
        mapping[sf] = tf
    source_frames, target_frames = sorted(mapping), sorted(mapping.values())
    if (source_frames != list(range(source_frames[0], source_frames[-1] + 1)) or
            target_frames != list(range(target_frames[0], target_frames[-1] + 1)) or
            [mapping[x] for x in source_frames] != target_frames):
        raise ValueError('mapping is not consecutive and monotonic')
    inverse = {v: k for k, v in mapping.items()}
    left = [x for x in map(_collision, source) if x is not None and x['frame'] in mapping]
    right = [x for x in map(_collision, target) if x is not None and x['frame'] in inverse]
    def key(event, source_side):
        frame = event['frame'] if source_side else inverse[event['frame']]
        return (frame, event['change'], event['type'], event['actor_type'])
    groups = sorted({key(x, True) for x in left} | {key(x, False) for x in right})
    pairs, differences = [], []
    for group in groups:
        a = sorted((x for x in left if key(x, True) == group), key=lambda x: x['location'])
        b = sorted((x for x in right if key(x, False) == group), key=lambda x: x['location'])
        if len(a) != len(b):
            differences.append({'group': list(group), 'source_count': len(a), 'target_count': len(b)})
        for x, y in zip(a, b):
            distance = math.dist(x['location'], y['location'])
            pair = {'source': x, 'target': y, 'location_error_m': distance}
            pairs.append(pair)
            if distance > location_tolerance_m:
                differences.append({'group': list(group), 'location_error_m': distance})
    return {'scope': 'observed collision event rows in mapped control interval; diagnostic only',
            'source_frame_range': [source_frames[0], source_frames[-1]],
            'target_frame_range': [target_frames[0], target_frames[-1]],
            'location_tolerance_m': location_tolerance_m,
            'source_collision_rows': len(left), 'target_collision_rows': len(right),
            'observed_collisions_match': not differences, 'pairs': pairs, 'differences': differences,
            'limitations': ['event logs are not cryptographically bound to traces',
                'missing callbacks or missing log rows cannot be detected from these logs alone',
                'actor IDs are episode-local and not used as identity proof',
                'same-frame multiple events are paired by sorted locations, not object identity',
                'final submitted control effect may fall outside the mapped interval',
                'matching collisions does not establish hidden scenario state or acceptance']}
