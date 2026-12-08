"""Align a controlled, forward dense route to an already moving ego."""
import math


def align_controlled_route(gps_route, world_route, ego_transform):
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
    if distances[index] >= 2. or yaw_error > 45. or len(world_route) - index < 20:
        raise ValueError('ego is not aligned with a sufficiently long controlled route')
    return gps_route[index:], world_route[index:], {
        'scope': 'controlled route suffix, not a recovered benchmark route',
        'original_start_distance_m': distances[0], 'aligned_start_distance_m': distances[index],
        'removed_waypoints': index, 'original_waypoints': len(world_route),
        'used_waypoints': len(world_route) - index, 'heading_error_degrees': yaw_error}
