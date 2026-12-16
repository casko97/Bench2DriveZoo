"""Build PDM-Lite's ``active_scenarios`` from live Bench2Drive scenarios.

PDM-Lite's own scenario files append one entry per obstacle scenario when it is
created. Bench2Drive's files do not, so the same entries are rebuilt here from
the running scenario. Entries follow Garage revision 48e6a6d; see each class's
``_initialize_actors`` there. No other scenario type gives PDM-Lite any entry.
"""
import hashlib
import math
from pathlib import Path

from .benchmark_pdm_context import GARAGE_AUTOPILOT_SHA256

NO_ENTRY_TYPES = frozenset((
    'BlockedIntersection', 'ControlLoss', 'CrossingBicycleFlow', 'DynamicObjectCrossing', 'EnterActorFlow',
    'HardBreakRoute', 'HighwayCutIn', 'HighwayExit', 'InterurbanActorFlow', 'InterurbanAdvancedActorFlow',
    'MergerIntoSlowTraffic', 'MergerIntoSlowTrafficV2', 'NonSignalizedJunctionLeftTurn',
    'NonSignalizedJunctionLeftTurnEnterFlow', 'NonSignalizedJunctionRightTurn', 'OppositeVehicleRunningRedLight',
    'OppositeVehicleTakingPriority', 'ParkingCrossingPedestrian', 'ParkingCutIn', 'ParkingExit', 'PedestrianCrossing',
    'SequentialLaneChange', 'SignalizedJunctionLeftTurn', 'SignalizedJunctionLeftTurnEnterFlow',
    'SignalizedJunctionRightTurn', 'StaticCutIn', 'T_Junction', 'VanillaNonSignalizedTurn',
    'VanillaNonSignalizedTurnEncounterStopsign', 'VanillaSignalizedTurnEncounterGreenLight',
    'VanillaSignalizedTurnEncounterRedLight', 'VehicleTurningRoute', 'VehicleTurningRoutePedestrian'))
ENTRY_TYPES = frozenset((
    'Accident', 'AccidentTwoWays', 'ConstructionObstacle', 'ConstructionObstacleTwoWays', 'HazardAtSideLane',
    'HazardAtSideLaneTwoWays', 'InvadingTurn', 'ParkedObstacle', 'ParkedObstacleTwoWays',
    'VehicleOpensDoorTwoWays', 'YieldToEmergencyVehicle'))
PASSED_M, BESIDE_M = -6., 6.
_NOT_STARTED = [False, 1e9, 1e9, False]


def _require(condition, message):
    if not condition:
        raise ValueError(message)


def _two_way_name(base, scenario, waypoint):
    """Garage decides from the neighbouring lane, as some routes are mislabelled."""
    lane = waypoint.get_left_lane() if scenario._direction == 'right' else waypoint.get_right_lane()
    _require(lane is not None, 'no lane to pass the obstacle')
    return base if lane.lane_id * waypoint.lane_id > 0 else base + 'TwoWays'


def _entry(scenario):
    """Return Garage's (name, data) entry for a newly created scenario."""
    name, actors = type(scenario).__name__, list(scenario.other_actors)
    if name in ('Accident', 'AccidentTwoWays'):
        _require(len(actors) == 4, 'unexpected accident actors')
        return name, [actors[1], actors[3], scenario._direction] + _NOT_STARTED
    if name in ('ParkedObstacle', 'ParkedObstacleTwoWays'):
        _require(len(actors) == 2, 'unexpected parked-obstacle actors')
        return (_two_way_name('ParkedObstacle', scenario, scenario._vehicle_wp),
                [actors[1], None, scenario._direction] + _NOT_STARTED)
    if name in ('ConstructionObstacle', 'ConstructionObstacleTwoWays'):
        _require(len(actors) > 4 and actors[1].type_id == 'static.prop.trafficwarning' and
                 actors[-2].type_id == 'static.prop.constructioncone', 'unexpected construction actors')
        return (_two_way_name('ConstructionObstacle', scenario, scenario._construction_wp),
                [actors[1], actors[-2], scenario._direction] + _NOT_STARTED)
    if name == 'VehicleOpensDoorTwoWays':
        return name, [scenario._parked_actor, None, scenario._direction] + _NOT_STARTED
    if name in ('HazardAtSideLane', 'HazardAtSideLaneTwoWays'):
        _require(len(actors) == 2, 'unexpected side-lane hazard actors')
        return name, [actors[0], actors[1]] + _NOT_STARTED
    if name == 'YieldToEmergencyVehicle':
        _require(len(actors) == 1, 'unexpected emergency-vehicle actors')
        return name, [actors[0], None] + _NOT_STARTED
    if name == 'InvadingTurn':
        _require(len(actors) > 1, 'unexpected invading-turn actors')
        return name, [actors[-1], actors[0], scenario._true_offset]
    raise ValueError('no entry rule for ' + name)


def _route_position(route, location):
    """Distance along the dense route of its point closest to a location."""
    travelled = best = 0.
    closest, previous = math.inf, None
    for item in route:
        point = item[0].location
        if previous is not None:
            travelled += math.hypot(point.x - previous.x, point.y - previous.y)
        distance = math.hypot(point.x - location.x, point.y - location.y)
        if distance < closest:
            closest, best = distance, travelled
        previous = point
    return best


def _ahead(ego, actor):
    """Signed distance along the ego's heading, ignoring height."""
    transform, location = ego.get_transform(), actor.get_location()
    forward = transform.get_forward_vector()
    return ((location.x - transform.location.x) * forward.x + (location.y - transform.location.y) * forward.y)


def inspect_pdm_context(route_scenario, ego, garage_autopilot):
    """Describe what PDM-Lite should be told at takeover, or why it cannot be."""
    configs = list(route_scenario.scenario_configurations)
    pending = list(route_scenario.missing_scenario_configurations)
    scenarios = list(route_scenario.list_scenarios)
    reasons, entries, notes = [], [], []
    digest = hashlib.sha256(Path(garage_autopilot).read_bytes()).hexdigest()
    if digest != GARAGE_AUTOPILOT_SHA256:
        reasons.append('unrecognized PDM-Lite source')
    for config in configs:
        if config.type not in NO_ENTRY_TYPES | ENTRY_TYPES:
            reasons.append('unknown scenario type: ' + config.type)
    for config in pending:
        # Garage would add this entry later, when the scenario is created.
        if config.type in ENTRY_TYPES:
            reasons.append('obstacle scenario not created yet: ' + config.type)
    created = [s for s in scenarios if type(s).__name__ in ENTRY_TYPES]
    expected = [c for c in configs if c.type in ENTRY_TYPES and c not in pending]
    if len(created) != len(expected):
        reasons.append('obstacle scenario failed to start')
    for scenario in created:
        try:
            name, data = _entry(scenario)
            first, last = data[0], data[1] if data[1] is not None else data[0]
            if not first.is_alive or not last.is_alive:
                notes.append(name + ': actors already removed')  # Garage drops these entries too.
                continue
            if name == 'YieldToEmergencyVehicle':
                # It starts underground behind ego, and is done once ahead.
                distances = [_ahead(ego, first)]
                if distances[0] > 0 and first.get_location().z > ego.get_location().z - 50:
                    notes.append(name + ': emergency vehicle already ahead')
                    continue
            else:
                here = _route_position(route_scenario.route, ego.get_location())
                distances = [_route_position(route_scenario.route, a.get_location()) - here for a in (first, last)]
            if name == 'YieldToEmergencyVehicle':
                pass
            elif max(distances) < PASSED_M:
                notes.append(name + ': obstacle already passed')
                continue
            elif name != 'InvadingTurn' and min(distances) < BESIDE_M:
                reasons.append('takeover beside the obstacle; progress of the manoeuvre is unknown')
                continue
            entries.append({'type': name, 'distance_ahead_m': distances[0], 'data': [
                {'actor_id': v.id, 'type_id': v.type_id} if hasattr(v, 'type_id') else v for v in data]})
        except (AttributeError, IndexError, ValueError) as exc:
            reasons.append('{}: {}'.format(type(scenario).__name__, exc))
    return {'schema': 'feedback-pdm-context-v1', 'garage_autopilot_sha256': digest,
            'configured': [c.type for c in configs],
            'pending': [c.type for c in pending], 'created': [type(s).__name__ for s in scenarios],
            'active_scenarios': entries, 'notes': notes, 'unsupported_reasons': reasons, 'supported': not reasons}


def decode_active_scenarios(entries, get_actor):
    """Turn the JSON entries back into Garage's mutable (name, data) tuples."""
    if not isinstance(entries, list):
        raise ValueError('active scenarios must be a list')
    result = []
    for entry in entries:
        if entry['type'] not in ENTRY_TYPES:
            raise ValueError('invalid active scenario type')
        data = []
        for value in entry['data']:
            if isinstance(value, dict):
                actor = get_actor(value['actor_id'])
                if actor is None or actor.type_id != value['type_id']:
                    raise RuntimeError('scenario actor {} is unavailable'.format(value['actor_id']))
                value = actor
            data.append(value)
        result.append((entry['type'], data))
    return result
