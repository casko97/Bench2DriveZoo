"""Detect that the driver has stopped making progress without a red light.

The benchmark reports a blocked agent only after 60 s below 0.1 m/s, which a
creeping car never reaches. Nothing here changes the simulation.
"""
from collections import deque
import math

QUEUE_LENGTH_M, QUEUE_WIDTH_M, SAME_HEADING_DEG = 40., 4., 30.


class StuckDetector:
    def __init__(self, seconds=10., max_distance_m=2.):
        if not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) and v > 0
                   for v in (seconds, max_distance_m)):
            raise ValueError('stuck seconds and max_distance_m must be positive numbers')
        self.seconds, self.max_distance = float(seconds), float(max_distance_m)
        self.history = deque()

    def reset(self):
        self.history.clear()

    def observe(self, time, position, waiting):
        """Return evidence once stuck. ``waiting`` is called only when it matters."""
        self.history.append((time, position[0], position[1]))
        # Keep one sample at or before the start of the period.
        while len(self.history) > 1 and self.history[1][0] <= time - self.seconds + 1e-6:
            self.history.popleft()
        if time - self.history[0][0] < self.seconds - 1e-6:
            return None
        moved = max(math.hypot(x - position[0], y - position[1]) for _, x, y in self.history)
        if moved >= self.max_distance:
            return None
        self.reset()  # A legitimate wait, like a reported event, starts a new period.
        if waiting():
            return None
        return {'source': 'STUCK', 'seconds': self.seconds, 'moved_m': moved,
                'message': 'Agent moved {:.2f} m in {:.0f} s without a red light'.format(moved, self.seconds)}


def _at_stop_light(vehicle):
    return vehicle.is_at_traffic_light() and str(vehicle.get_traffic_light_state()).rsplit('.', 1)[-1] in ('Red', 'Yellow')


def waiting_at_light(ego, vehicles):
    """Whether ego, or a vehicle queuing ahead of it in its direction, has a red light."""
    if _at_stop_light(ego):
        return True
    here = ego.get_transform()
    yaw = math.radians(here.rotation.yaw)
    for other in vehicles:
        if other.id == ego.id:
            continue
        there = other.get_transform()
        dx, dy = there.location.x - here.location.x, there.location.y - here.location.y
        ahead, aside = dx * math.cos(yaw) + dy * math.sin(yaw), dy * math.cos(yaw) - dx * math.sin(yaw)
        turn = abs((there.rotation.yaw - here.rotation.yaw + 180.) % 360. - 180.)
        if (0 < ahead <= QUEUE_LENGTH_M and abs(aside) <= QUEUE_WIDTH_M and turn <= SAME_HEADING_DEG and
                _at_stop_light(other)):
            return True
    return False
