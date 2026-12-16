"""Compare a recorded window's dynamic actors to its same-frame world trace."""
import math


def _xyz(value):
    result = [float(value[k]) for k in ('x', 'y', 'z')] if isinstance(value, dict) else list(value)
    if len(result) != 3 or not all(math.isfinite(x) for x in result):
        raise ValueError('invalid actor vector')
    return result


def compare_actor_coverage(world, recorded, radius_m):
    """Use same-episode IDs and a horizontal radius; make missing actors explicit."""
    if not math.isfinite(radius_m) or radius_m <= 0:
        raise ValueError('radius must be positive and finite')
    if world['frame'] != world['end_frame'] or world['failures']:
        raise ValueError('world actor observation is incomplete')
    ego = recorded['ego_state']
    trace_egos = [a for a in world['actors'] if a['id'] == world['ego_id']]
    if len(trace_egos) != 1 or ego['id'] != world['ego_id'] or ego['type'] != trace_egos[0]['type']:
        raise ValueError('ego identity differs')
    origin = _xyz(trace_egos[0]['transform']['location'])
    observed = {}
    for actor in recorded['actor_states']:
        if actor['id'] in observed:
            raise ValueError('duplicate window actor')
        observed[actor['id']] = actor
    truth = {}
    for actor in world['actors']:
        if actor['id'] == world['ego_id'] or not actor['type'].startswith(('vehicle.', 'walker.pedestrian.')):
            continue
        if actor['id'] in truth:
            raise ValueError('duplicate trace actor')
        distance = math.dist(_xyz(actor['transform']['location'])[:2], origin[:2])
        if distance < radius_m:
            truth[actor['id']] = (actor, distance)
    missing, mismatch, matched = [], [], []
    for ident, (actor, distance) in sorted(truth.items()):
        captured = observed.get(ident)
        if captured is None:
            missing.append({'id': ident, 'type': actor['type'], 'distance_xy_m': distance})
            continue
        if captured['type'] != actor['type']:
            mismatch.append({'id': ident, 'trace_type': actor['type'], 'window_type': captured['type']})
            continue
        matched.append({'id': ident, 'type': actor['type'], 'distance_xy_m': distance,
                        'position_error_m': math.dist(_xyz(actor['transform']['location']), _xyz(captured['location'])),
                        'velocity_error_mps': math.dist(_xyz(actor['velocity']), _xyz(captured['velocity_mps']))})
    return {'trace_dynamic_actors': len(truth), 'matched': matched, 'missing': missing,
            'type_mismatches': mismatch}


def validate_annotation_coverage(coverage, pair, pair_sha256, required_radius=100.):
    """Reject coverage reports that cannot support the annotation actor radius."""
    radius = coverage.get('radius_xy_m')
    if (coverage.get('training_ready') is not False or coverage.get('pair_sha256') != pair_sha256 or
            coverage.get('source_trace_sha256') != pair.get('source_trace_sha256') or
            type(radius) not in (int, float) or not math.isfinite(radius) or radius < required_radius):
        raise ValueError('incompatible source actor coverage')
    rows = coverage.get('samples', [])
    if [row.get('frame') for row in rows] != [s['original_source_frame'] for s in pair['samples']]:
        raise ValueError('source actor coverage frames are incomplete')
    for row in rows:
        matched, missing, mismatches = row.get('matched'), row.get('missing'), row.get('type_mismatches')
        if (not isinstance(matched, list) or not isinstance(missing, list) or not isinstance(mismatches, list) or
                missing or mismatches or row.get('trace_dynamic_actors') != len(matched)):
            raise ValueError('source actor coverage has missing or mismatched actors')
    return {'radius_xy_m': radius, 'samples': len(rows),
            'matched_actor_observations': sum(len(row['matched']) for row in rows)}
