"""Approximate sampled actor footprints; not CARLA collision detection."""
import math


def footprint(actor, box):
    location = actor['transform']['location']
    yaw = math.radians(actor['transform']['rotation'][1])
    offset = box['location']
    extent = box['extent']
    box_rotation = box['rotation_degrees']
    values = [*location, yaw, offset['x'], offset['y'], extent['x'], extent['y'], box_rotation['yaw']]
    if not all(math.isfinite(float(x)) for x in values) or extent['x'] <= 0 or extent['y'] <= 0:
        raise ValueError('invalid box geometry')
    c, s = math.cos(yaw), math.sin(yaw)
    center = (location[0] + c * offset['x'] - s * offset['y'],
              location[1] + s * offset['x'] + c * offset['y'])
    heading = yaw + math.radians(box_rotation['yaw'])
    axes = ((math.cos(heading), math.sin(heading)), (-math.sin(heading), math.cos(heading)))
    return {'center': center, 'axes': axes, 'extents': (extent['x'], extent['y'])}


def separating_axis_gap(left, right):
    """Largest positive SAT gap, or zero when planar rectangles overlap.

    This is not Euclidean clearance. It ignores height and pitch/roll.
    """
    delta = (right['center'][0] - left['center'][0], right['center'][1] - left['center'][1])
    def dot(a, b):
        return a[0]*b[0] + a[1]*b[1]
    def radius(rect, axis):
        return sum(e * abs(dot(v, axis)) for e, v in zip(rect['extents'], rect['axes']))
    gaps = [abs(dot(delta, axis)) - radius(left, axis) - radius(right, axis)
            for axis in left['axes'] + right['axes']]
    return max(0., max(gaps))
