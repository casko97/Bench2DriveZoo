"""Read nearby CARLA LightManager lights without changing their state."""
import math


def observe_street_lights(world, ego, radius_m=150.):
    if type(radius_m) not in (int, float) or not math.isfinite(radius_m) or radius_m <= 0:
        raise ValueError('invalid street-light radius')
    before = world.get_snapshot().frame
    origin = ego.get_location()
    result = []
    for light in world.get_lightmanager().get_all_lights():
        location = light.location
        distance = math.sqrt((location.x-origin.x)**2 + (location.y-origin.y)**2 + (location.z-origin.z)**2)
        if distance > radius_m:
            continue
        color = light.color
        row = {'id': int(light.id), 'location': [float(location.x), float(location.y), float(location.z)],
               'is_on': bool(light.is_on), 'intensity': float(light.intensity),
               'color': [int(color.r), int(color.g), int(color.b)], 'group': str(light.light_group)}
        if not math.isfinite(row['intensity']) or any(not math.isfinite(v) for v in row['location']):
            raise ValueError('invalid street-light observation')
        result.append(row)
    if len({item['id'] for item in result}) != len(result):
        raise ValueError('duplicate light IDs')
    result.sort(key=lambda item: item['id'])
    after = world.get_snapshot().frame
    return {'start_frame': before, 'end_frame': after, 'radius_m': radius_m,
            'ego_location': [float(origin.x), float(origin.y), float(origin.z)], 'lights': result,
            'limitations': ['light manager reads may be stale or non-atomic',
                            'client light locations may remain cached from a prior map after a world load',
                            'frame equality does not prove render-time state',
                            'light IDs are episode-local and hidden render state is not captured']}


def compare_street_lights(source, target):
    def index(observation):
        rows = observation['lights']
        groups = {}
        for row in rows:
            key = (tuple(round(v, 2) for v in row['location']), row['group'])
            groups.setdefault(key, []).append(row)
        return groups
    a, b = index(source), index(target)
    differences, ambiguous, matched = [], [], 0
    for key in sorted(a.keys() | b.keys()):
        left, right = a.get(key, []), b.get(key, [])
        if len(left) > 1 or len(right) > 1:
            ambiguous.append({'key': key, 'source_count': len(left), 'target_count': len(right)})
        elif not left or not right:
            differences.append({'key': key, 'reason': 'missing light'})
        else:
            x, y = left[0], right[0]
            matched += 1
            if (x['is_on'], x['color'], x['intensity']) != (y['is_on'], y['color'], y['intensity']):
                differences.append({'key': key, 'source': x, 'target': y})
    return {'source_count': len(source['lights']), 'target_count': len(target['lights']),
            'matched_unique': matched, 'ambiguous': ambiguous, 'differences': differences,
            'limitations': ['location and group do not prove identity', 'light RPC reads are not atomic',
                            'client light locations may remain cached from a prior map after a world load',
                            'observed light state does not establish render-time state']}
