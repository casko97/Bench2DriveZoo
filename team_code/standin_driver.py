"""Pure-pursuit route following without any perception, or playback of a recording."""
import json
import math

BEND_SPEED, BEND_DEGREES = 4.5, 20.
WHEELBASE, MAX_STEER = 2.9, math.radians(70)


def recorded_controls(trace):
    """Steer, throttle and brake of every step in a determinism trace."""
    with open(str(trace)) as stream:
        rows = [json.loads(line) for line in stream if '"submitted_control"' in line]
    return [tuple(r['submitted_command'][k] for k in ('steer', 'throttle', 'brake'))
            for r in rows if r['kind'] == 'submitted_control']


def _wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def shift_left(points, offset):
    """Move a route sideways; CARLA's y axis points right of x."""
    result = []
    for i, (x, y) in enumerate(points):
        (a, b), (c, d) = points[max(i - 1, 0)], points[min(i + 1, len(points) - 1)]
        length = math.hypot(c - a, d - b) or 1.
        result.append((x + offset * (d - b) / length, y - offset * (c - a) / length))
    return result


class RouteFollower:
    def __init__(self, points, speed):
        self.points, self.speed, self.index = list(points), speed, 0
        if len(self.points) < 2:
            raise ValueError('route needs at least two points')

    def _ahead(self, distance):
        """Index of the route point this far beyond the current one."""
        index, travelled = self.index, 0.
        while index + 1 < len(self.points) and travelled < distance:
            travelled += math.dist(self.points[index], self.points[index + 1])
            index += 1
        return index

    def _heading(self, index):
        index = min(index, len(self.points) - 2)
        (x, y), (u, v) = self.points[index:index + 2]
        return math.atan2(v - y, u - x)

    def step(self, x, y, yaw_degrees, speed):
        """Return steer, throttle and brake in CARLA's left-handed frame."""
        window = range(self.index, self._ahead(15.) + 1)
        self.index = min(window, key=lambda i: math.dist(self.points[i], (x, y)))
        target = self.points[self._ahead(max(4., .7 * speed))]
        distance = max(math.dist(target, (x, y)), 1.)
        angle = _wrap(math.atan2(target[1] - y, target[0] - x) - math.radians(yaw_degrees))
        steer = math.atan2(2 * WHEELBASE * math.sin(angle), distance) / MAX_STEER
        bend = max(abs(_wrap(self._heading(self._ahead(d)) - self._heading(self.index))) for d in (5., 10., 15.))
        error = (min(self.speed, BEND_SPEED) if bend > math.radians(BEND_DEGREES) else self.speed) - speed
        throttle = min(max(.25 + .3 * error, 0.), .75) if error > -.5 else 0.
        return min(max(steer, -1.), 1.), throttle, min(max(-.2 * error, 0.), 1.) if error < -1. else 0.
