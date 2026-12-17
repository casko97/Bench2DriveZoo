"""Decide when PDM has resolved the situation it took over, and name the phases.

The evaluator uses this to end a run, and the checks repeat it from the trace,
so both always apply the same rule. The situation is resolved once the car

- is moving, outside a junction, and back on the route;
- does not slow for a red light or stop sign;
- has passed every obstacle PDM was told about at the takeover; and
- has driven ``CLEAR_M`` since it last stood still (or since the takeover).
"""
import math

FPS = 20
CLEAR_M = 15.
STOPPED_MPS, MOVING_MPS, DEPARTED_MPS = .1, 2., 1.
ROUTE_M = 2.
PASSED_M = 6.  # Beyond the obstacle's last actor, as for an obstacle that was passed before the takeover.
TAIL_FRAMES = 60  # A planning target needs three seconds of future.
MINIMUM_FRAMES = 120
DEFAULT_LIMIT_SECONDS = 45
GO_SECONDS = 1.
WAIT_STRIDE = 10  # Of the 10 Hz samples, so one per second.
MOVING_OBSTACLES = ('YieldToEmergencyVehicle',)


class RouteLine:
    """Distance along and beside the route, searched near the previous place."""
    def __init__(self, points):
        self.points = [(float(x), float(y)) for x, y in points]
        self.starts = [0.]
        for a, b in zip(self.points, self.points[1:]):
            self.starts.append(self.starts[-1] + math.dist(a, b))
        if len(self.points) < 2:
            raise ValueError('a route needs at least two points')

    def locate(self, place, low=-math.inf, high=math.inf):
        best = None
        for i, (a, b) in enumerate(zip(self.points, self.points[1:])):
            if self.starts[i + 1] < low or self.starts[i] > high:
                continue
            dx, dy = b[0] - a[0], b[1] - a[1]
            length = dx * dx + dy * dy
            t = 0. if not length else min(1., max(0., ((place[0] - a[0]) * dx + (place[1] - a[1]) * dy) / length))
            distance = math.dist(place, (a[0] + t * dx, a[1] + t * dy))
            if best is None or distance < best[1]:
                best = self.starts[i] + t * math.sqrt(length), distance
        return best if best is not None else self.locate(place)


class ResolutionMonitor:
    """Feed every PDM-driven frame in order, starting with the takeover."""
    def __init__(self, route, obstacles=()):
        self.route, self.obstacles = RouteLine(route), [tuple(p[:2]) for p in obstacles]
        self.frames, self.resolved_index = 0, None
        self.travelled = 0.
        self.previous = self.progress = self.obstacle_end = None
        self.missing = []

    def observe(self, place, diagnostic):
        place, speed = tuple(place[:2]), float(diagnostic['speed'])
        if self.previous is None:
            self.progress, lateral = self.route.locate(place)
            self.obstacle_end = max((self.route.locate(p, self.progress - 10., self.progress + 200.)[0]
                                     for p in self.obstacles), default=None)
        else:
            self.travelled += math.dist(place, self.previous)
            self.progress, lateral = self.route.locate(place, self.progress - 10., self.progress + 30.)
        self.previous = place
        if speed < STOPPED_MPS:
            self.travelled = 0.
        self.missing = [name for name, failed in (
            ('moving', speed < MOVING_MPS), ('clear of the last stop', self.travelled < CLEAR_M),
            ('outside a junction', bool(diagnostic['junction'])), ('back on the route', lateral > ROUTE_M),
            ('no red light', bool(diagnostic['light_hazard'])), ('no stop sign', bool(diagnostic['stop_sign_hazard'])),
            ('past the obstacle', self.obstacle_end is not None and self.progress < self.obstacle_end + PASSED_M))
            if failed]
        if not self.missing and self.resolved_index is None:
            self.resolved_index = self.frames
        self.frames += 1

    @property
    def complete(self):
        """Whether the run can end: resolved, and with enough driving after it."""
        return (self.resolved_index is not None and self.frames > self.resolved_index + TAIL_FRAMES and
                self.frames > MINIMUM_FRAMES)


def obstacle_places(context, actors):
    """Places of the fixed obstacles PDM was told about; ``actors`` maps id to (x, y, ...)."""
    places = []
    for entry in context.get('active_scenarios', []):
        if entry['type'] in MOVING_OBSTACLES:
            continue
        places += [actors[v['actor_id']] for v in entry['data'] if isinstance(v, dict)]
    return places


def route_points(route):
    return [(p['location']['x'], p['location']['y']) for p in route]


def driven_rows(target):
    return [r for r in target if r.get('kind') in ('diagnostic_pdm_control', 'pdm_extension_control')]


def assess_resolution(target, target_frames, trigger_type, limit_frames):
    """Repeat the rule from a trace. Only an event where VAD was stuck must be resolved.

    After a collision or lane departure, stopping safely can be the right correction.
    """
    rows, frames = driven_rows(target), {f['frame']: f for f in target_frames}
    start = next(r for r in target if r.get('kind') == 'diagnostic_pdm_start')
    route = next(r for r in target if r.get('kind') == 'dense_route')['route']

    def places(number):
        return {a['id']: a['transform']['location'] for a in frames[number]['actors']}
    context = start.get('context', {})
    monitor = ResolutionMonitor(route_points(route), obstacle_places(context, places(rows[0]['frame'])))
    for row in rows:
        monitor.observe(places(row['frame'])[frames[row['frame']]['ego_id']], row['policy_diagnostic'])
    last, speeds = rows[-1]['policy_diagnostic'], [r['policy_diagnostic']['speed'] for r in rows]
    # A run that ended before its limit without being complete reached the end of the route.
    ended_early = len(rows) < limit_frames and not monitor.complete
    if monitor.resolved_index is not None:
        outcome = 'resolved'
    elif ended_early and not set(monitor.missing) - {'clear of the last stop', 'back on the route'}:
        outcome = 'resolved'  # Drove off the end of the route.
    elif last['light_hazard'] and last['speed'] < STOPPED_MPS:
        outcome = 'red_light'
    else:
        outcome = 'unresolved'
    reasons = []
    if trigger_type == 'stuck' and outcome != 'resolved':
        reasons = ['PDM still waits at a red light' if outcome == 'red_light' else 'PDM did not resolve the situation']
    clear = [r for r in rows if any(o.get('path_clear') for o in r['policy_diagnostic'].get('obstacles') or [])]
    return {'outcome': outcome, 'reasons': reasons, 'driven_seconds': (len(rows) - 1) / FPS, 'ended_early': ended_early,
            'resolved_seconds': None if monitor.resolved_index is None else monitor.resolved_index / FPS,
            'missing_at_end': monitor.missing, 'waiting_for': last.get('speed_reduced_by_obj_type') if reasons else None,
            'path_clear_seconds': (clear[0]['frame'] - rows[0]['frame']) / FPS if clear else None,
            'phases': name_phases(speeds, monitor.resolved_index)}


def name_phases(speeds, resolved_index=None):
    """Split the drive into [phase, first second, last second].

    ``waiting`` starts at a standstill and lasts until the car drives off for
    good, so creeping does not end it. ``go`` is one second either side of that.
    """
    names, waiting = [], False
    for index, speed in enumerate(speeds):
        waiting = speed < STOPPED_MPS or (waiting and speed < DEPARTED_MPS)
        names.append('waiting' if waiting else 'driving')
    go, margin = [], int(GO_SECONDS * FPS)
    for index in range(1, len(names)):
        if names[index - 1] == 'waiting' and names[index] != 'waiting':
            # The car left when it last stood still, not when it reached DEPARTED_MPS.
            go.append(max(i for i in range(index) if speeds[i] < STOPPED_MPS))
    # A stop after the resolution, such as the next red light, belongs to another situation.
    last_wait = max((i for i, name in enumerate(names[:resolved_index]) if name == 'waiting'), default=None)
    for index, name in enumerate(names):
        departed = last_wait is not None and index > last_wait  # Driving between two stops is still the approach.
        if any(abs(index - g) <= margin for g in go):
            names[index] = 'go'
        elif name == 'driving':
            names[index] = ('after' if resolved_index is not None and index >= resolved_index else
                            'passing' if departed else 'approach')
    result = []
    for index, name in enumerate(names):
        if result and result[-1][0] == name:
            result[-1][2] = index / FPS
        else:
            result.append([name, index / FPS, index / FPS])
    return result


def phase_at(phases, seconds):
    return next((name for name, first, last in phases if first - 1e-6 <= seconds <= last + 1e-6), None)


def select_for_training(samples):
    """Set ``training``: every usable PDM sample, but only one per second of waiting.

    A long wait would otherwise mostly teach standing still. The clip keeps all
    frames, because the history must be continuous.
    """
    waited = 0
    for sample in samples:
        chosen = sample['driver'] == 'pdm' and sample['planning_target']
        if sample.get('phase') == 'waiting':
            chosen, waited = chosen and waited % WAIT_STRIDE == 0, waited + 1
        else:
            waited = 0
        sample['training'] = chosen
    return samples
