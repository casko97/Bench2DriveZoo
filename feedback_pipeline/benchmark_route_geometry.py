"""Diagnostic projection onto a paired benchmark route; never authorizes takeover."""
import math


def inspect_route_geometry(rows, ego_location, ego_yaw, ambiguity_distance_m=0.25,
                           ambiguity_progress_m=10.0):
    if not isinstance(rows, list) or len(rows) < 2:
        raise ValueError('at least two route points are required')
    if (len(ego_location) != 3 or any(not math.isfinite(float(v)) for v in ego_location) or
            not math.isfinite(float(ego_yaw)) or not math.isfinite(ambiguity_distance_m) or
            not math.isfinite(ambiguity_progress_m) or ambiguity_distance_m < 0 or ambiguity_progress_m <= 0):
        raise ValueError('invalid ego pose or ambiguity threshold')
    points = []
    for row in rows:
        loc = row['location']
        p = tuple(float(loc[k]) for k in ('x', 'y', 'z'))
        if not all(math.isfinite(v) for v in p):
            raise ValueError('non-finite route point')
        points.append(p)
    segments, progress = [], 0.0
    x, y, z = (float(v) for v in ego_location)
    for i, (a, b) in enumerate(zip(points, points[1:])):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(dx, dy)
        if length <= 1e-9:
            continue
        along = ((x-a[0])*dx + (y-a[1])*dy) / (length*length)
        t = max(0.0, min(1.0, along))
        beyond = max(0.0, along - 1.0) * length
        px, py, pz = a[0] + t*dx, a[1] + t*dy, a[2] + t*(b[2]-a[2])
        heading = math.degrees(math.atan2(dy, dx))
        segments.append({'segment_index': i, 'fraction': t, 'progress_m': progress + t*length,
                         'lateral_distance_m': math.hypot(x-px, y-py), 'vertical_difference_m': abs(z-pz),
                         'heading_error_degrees': abs((float(ego_yaw)-heading+180.) % 360. - 180.)})
        progress += length
    if not segments:
        raise ValueError('route has no nonzero horizontal segments')
    best = min(segments, key=lambda row: row['lateral_distance_m'])
    # Past the last point, the distance to it is not a deviation from the route.
    best['beyond_route_end_m'] = beyond if best is segments[-1] else 0.0
    competing = [row for row in segments if row is not best and
                 row['lateral_distance_m'] <= best['lateral_distance_m'] + ambiguity_distance_m and
                 abs(row['progress_m']-best['progress_m']) >= ambiguity_progress_m]
    return {'scope': 'diagnostic projection; not policy route alignment or takeover validation',
            'closest': best, 'total_route_m': progress, 'remaining_route_m': progress-best['progress_m'],
            'ambiguous': bool(competing), 'competing_segments': competing,
            'ambiguity_distance_m': ambiguity_distance_m, 'ambiguity_progress_m': ambiguity_progress_m,
            'limitations': ['route is projected in XY; elevation is reported separately',
                            'nearest segment may not be the benchmark route progress at crossings',
                            'no policy compatibility, continuation horizon or scenario acceptance is asserted']}
