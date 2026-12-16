"""Compare opt-in TM decision observations without assuming actor identity."""
import json
import math
from pathlib import Path

BOOLEAN_FIELDS = ('collision_hazard', 'traffic_light_hazard', 'safe_after_junction', 'collision_emergency_stop')
NUMBER_FIELDS = ('vehicle_speed', 'speed_limit_kmh', 'max_target_velocity', 'dynamic_target_velocity',
                 'velocity_deviation', 'previous_velocity_deviation', 'throttle', 'brake', 'steer')


def read_decisions(path):
    rows = []
    with Path(path).open() as stream:
        for line in stream:
            row = json.loads(line)
            if (not isinstance(row, dict) or type(row.get('frame')) is not int or row['frame'] < 0 or
                    type(row.get('actor_id')) is not int or row['actor_id'] < 1 or
                    any(type(row.get(k)) is not bool for k in BOOLEAN_FIELDS) or
                    any(k not in row or (row[k] is not None and (type(row[k]) not in (int, float) or not math.isfinite(row[k])))
                        for k in NUMBER_FIELDS)):
                raise ValueError('invalid TM decision record')
            rows.append(row)
    if not rows:
        raise ValueError('empty TM decision trace')
    return rows


def compare_decisions(source, target, source_anchor, target_anchor, actor_mapping, offsets, *, reference_mapping=None):
    if (type(source_anchor) is not int or type(target_anchor) is not int or
            not isinstance(actor_mapping, dict) or not actor_mapping or
            any(type(a) is not int or type(b) is not int or a < 1 or b < 1 for a, b in actor_mapping.items()) or
            len(set(actor_mapping.values())) != len(actor_mapping) or
            any(type(offset) is not int or offset < 0 for offset in offsets)):
        raise ValueError('invalid TM comparison mapping or frames')
    reference_mapping = actor_mapping if reference_mapping is None else reference_mapping
    if (not isinstance(reference_mapping, dict) or
            any(type(a) is not int or type(b) is not int or a < 1 or b < 1 for a, b in reference_mapping.items()) or
            len(set(reference_mapping.values())) != len(reference_mapping) or
            any(reference_mapping.get(a) != b for a, b in actor_mapping.items())):
        raise ValueError('invalid TM reference mapping')
    def index(rows):
        result = {}
        for row in rows:
            result.setdefault((row['frame'], row['actor_id']), []).append(row)
        return result
    left, right = index(source), index(target)
    comparisons, unavailable = [], []
    for offset in offsets:
        for source_id, target_id in sorted(actor_mapping.items()):
            a, b = left.get((source_anchor + offset, source_id), []), right.get((target_anchor + offset, target_id), [])
            if len(a) != 1 or len(b) != 1:
                unavailable.append({'offset': offset, 'source_actor_id': source_id,
                                    'source_records': len(a), 'target_records': len(b)})
                continue
            a, b = a[0], b[0]
            flags = [key for key in BOOLEAN_FIELDS if a[key] != b[key]]
            numerical = {key: (None if a.get(key) is None or b.get(key) is None else b[key] - a[key])
                         for key in NUMBER_FIELDS}
            source_hazard = a.get('collision_actor_id')
            expected_hazard = 0 if source_hazard == 0 else reference_mapping.get(source_hazard)
            comparisons.append({'offset': offset, 'source_actor_id': source_id, 'target_actor_id': target_id,
                                'different_flags': flags, 'numerical_differences': numerical,
                                'mapped_collision_actor_matches': (None if expected_hazard is None else
                                                                   expected_hazard == b.get('collision_actor_id')),
                                'source': a, 'target': b})
    return {'training_ready': False, 'source_anchor': source_anchor, 'target_anchor': target_anchor,
            'comparisons': comparisons, 'unavailable': unavailable,
            'scope': 'observed physical-vehicle TM decisions; not a full TM checkpoint or command-order proof'}
