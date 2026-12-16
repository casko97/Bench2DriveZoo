"""Align a controlled, forward dense route to an already moving ego."""
import math


def assess_controlled_route(gps_route, world_route, ego_transform):
    """Explain whether the existing controlled-route alignment guard passes."""
    if (not isinstance(gps_route, list) or not isinstance(world_route, list) or
            len(gps_route) != len(world_route) or len(world_route) < 20):
        raise ValueError('controlled route must have at least 20 aligned points')
    ego = ego_transform.location
    yaw = ego_transform.rotation.yaw
    if any(not math.isfinite(float(value)) for value in (ego.x, ego.y, ego.z, yaw)):
        raise ValueError('invalid ego transform')
    distances = []
    for transform, _ in world_route:
        point = transform.location
        values = (point.x, point.y, point.z, transform.rotation.yaw)
        if any(not math.isfinite(float(value)) for value in values):
            raise ValueError('invalid route transform')
        distances.append(math.dist((ego.x, ego.y, ego.z), (point.x, point.y, point.z)))
    index = min(range(len(distances)), key=distances.__getitem__)
    route_yaw = world_route[index][0].rotation.yaw
    yaw_error = abs((yaw - route_yaw + 180.) % 360. - 180.)
    reasons = []
    if distances[index] >= 2.:
        reasons.append('distance_at_least_2m')
    if yaw_error > 45.:
        reasons.append('heading_error_above_45deg')
    if len(world_route) - index < 20:
        reasons.append('fewer_than_20_remaining_waypoints')
    return {
        'scope': 'controlled route suffix, not a recovered benchmark route',
        'original_start_distance_m': distances[0], 'aligned_start_distance_m': distances[index],
        'removed_waypoints': index, 'original_waypoints': len(world_route),
        'used_waypoints': len(world_route) - index, 'heading_error_degrees': yaw_error,
        'usable': not reasons, 'rejection_reasons': reasons}


def align_controlled_route(gps_route, world_route, ego_transform):
    evidence = assess_controlled_route(gps_route, world_route, ego_transform)
    if not evidence['usable']:
        raise ValueError('ego is not aligned with a sufficiently long controlled route: {}'.format(
            ', '.join(evidence['rejection_reasons'])))
    index = evidence['removed_waypoints']
    return gps_route[index:], world_route[index:], evidence


def diagnostic_reanchor_index(points, suffix_start_xy, ego_xy, points_per_meter):
    """Find a nearby index around the suffix start for the isolated diagnostic.

    This is not a production route selector and does not check route ambiguity;
    the caller must perform that check on the full benchmark route first.
    """
    if (len(points) == 0 or len(suffix_start_xy) != 2 or len(ego_xy) != 2 or
            type(points_per_meter) is not int or points_per_meter <= 0 or
            any(not math.isfinite(float(value)) for value in (*suffix_start_xy, *ego_xy))):
        raise ValueError('invalid diagnostic reanchor inputs')
    positions = []
    for point in points:
        if len(point) < 2 or any(not math.isfinite(float(value)) for value in point[:2]):
            raise ValueError('invalid diagnostic route point')
        positions.append((float(point[0]), float(point[1])))
    start = min(range(len(positions)), key=lambda index: math.dist(positions[index], suffix_start_xy))
    radius = 5 * points_per_meter
    low, high = max(0, start - radius), min(len(positions), start + radius + 1)
    selected = min(range(low, high), key=lambda index: math.dist(positions[index], ego_xy))
    distance = math.dist(positions[selected], ego_xy)
    if distance >= 3.0:
        raise ValueError('reanchored route point is outside diagnostic bounds')
    return {'index': selected, 'suffix_start_index': start, 'distance_xy_m': distance,
            'search_start_index': low, 'search_stop_index': high}
