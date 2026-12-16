"""Compare sampled weather and location-keyed traffic lights diagnostically."""
import math
from .benchmark_trace import WEATHER_FIELDS


def compare_environment(source, target):
    def lights(rows):
        result = {}
        if not isinstance(rows, list):
            raise ValueError('traffic light observations must be a list')
        for row in rows:
            location = row['transform']['location']
            if (not isinstance(location, list) or len(location) != 3 or
                    any(type(v) not in (int, float) or not math.isfinite(v) for v in location)):
                raise ValueError('invalid traffic light location')
            key = (row['type'], tuple(round(v, 2) for v in location))
            if key in result:
                raise ValueError('ambiguous traffic light location')
            if (not isinstance(row.get('state'), str) or type(row.get('frozen')) is not bool or
                    type(row.get('elapsed')) not in (int, float) or not math.isfinite(row['elapsed'])):
                raise ValueError('invalid traffic light state')
            result[key] = row
        return result
    a, b = lights(source.get('traffic_lights')), lights(target.get('traffic_lights'))
    differences = []
    elapsed_errors = []
    for key in sorted(a.keys() | b.keys()):
        x, y = a.get(key), b.get(key)
        if x is None or y is None:
            differences.append({'key': key, 'reason': 'missing light'})
            continue
        elapsed_errors.append(abs(x['elapsed'] - y['elapsed']))
        if (x['state'], x['frozen']) != (y['state'], y['frozen']):
            differences.append({'key': key, 'source_state': x['state'], 'target_state': y['state'],
                                'source_frozen': x['frozen'], 'target_frozen': y['frozen']})
    wa, wb = source.get('weather'), target.get('weather')
    if not isinstance(wa, dict) or not isinstance(wb, dict):
        raise ValueError('weather is missing')
    weather_errors = {}
    for name in WEATHER_FIELDS:
        x, y = wa.get(name), wb.get(name)
        if any(type(v) not in (int, float) or not math.isfinite(v) for v in (x, y)):
            raise ValueError('invalid weather field')
        weather_errors[name] = abs(x-y)
    return {'source_light_count': len(a), 'target_light_count': len(b),
            'light_differences': differences, 'maximum_elapsed_error_seconds': max(elapsed_errors, default=None),
            'weather_absolute_errors': weather_errors,
            'limitations': ['rounded location keys do not prove object identity',
                            'traffic light and weather RPC reads are not atomic',
                            'sampled environment does not establish hidden simulator state']}
