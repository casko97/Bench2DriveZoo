import json
from types import SimpleNamespace as NS

import pytest

from feedback_pipeline import pdm_scenario_context as module
from feedback_pipeline.pdm_scenario_context import ENTRY_TYPES, NO_ENTRY_TYPES, decode_active_scenarios, inspect_pdm_context


class Actor:
    def __init__(self, id, x, y=0., type_id='vehicle.car', alive=True, z=0.):
        self.id, self.type_id, self.is_alive = id, type_id, alive
        self.location = NS(x=x, y=y, z=z)

    def get_location(self):
        return self.location

    def get_transform(self):
        return NS(location=self.location, get_forward_vector=lambda: NS(x=1., y=0.))


def scenario(name, actors, **fields):
    item = type(name, (), {})()
    item.other_actors = actors
    vars(item).update(fields)
    return item


def lane(lane_id, left=None, right=None):
    return NS(lane_id=lane_id, get_left_lane=lambda: left, get_right_lane=lambda: right)


@pytest.fixture
def inspect(tmp_path, monkeypatch):
    source = tmp_path / 'autopilot.py'
    source.write_text('x')
    monkeypatch.setattr(module, 'GARAGE_AUTOPILOT_SHA256', module.hashlib.sha256(b'x').hexdigest())

    def run(types, scenarios=(), pending=(), ego_x=0., route=None):
        configs = [NS(type=t) for t in types]
        waiting = [c for c in configs if c.type in pending]
        route = route or [(NS(location=NS(x=float(x), y=0.)), None) for x in range(-50, 300)]
        return inspect_pdm_context(NS(scenario_configurations=configs, missing_scenario_configurations=waiting,
                                      list_scenarios=list(scenarios), route=route), Actor(1, ego_x), source)
    return run


def accident(x=40.):
    return scenario('Accident', [Actor(2, x, type_id='static.prop.warning'), Actor(3, x + 2), Actor(4, x + 10),
                                 Actor(5, x + 18)], _direction='right')


def test_types_are_disjoint_and_complete():
    assert not NO_ENTRY_TYPES & ENTRY_TYPES
    assert (len(NO_ENTRY_TYPES), len(ENTRY_TYPES)) == (33, 11)


@pytest.mark.parametrize('name', sorted(NO_ENTRY_TYPES))
def test_no_entry_types_are_supported_created_or_pending(inspect, name):
    for context in (inspect([name], [scenario(name, [])]), inspect([name], pending=[name])):
        assert context['supported'] and context['active_scenarios'] == []


def test_unknown_type_and_changed_source_are_rejected(inspect, monkeypatch):
    assert not inspect(['Nonsense'])['supported']
    monkeypatch.setattr(module, 'GARAGE_AUTOPILOT_SHA256', 'other')
    assert inspect(['ParkingCutIn'])['unsupported_reasons'] == ['unrecognized PDM-Lite source']


def test_obstacle_must_be_created(inspect):
    assert not inspect(['Accident'], pending=['Accident'])['supported']
    assert inspect(['Accident'])['unsupported_reasons'] == ['obstacle scenario failed to start']


def test_accident_entry_and_decoding(inspect):
    context = json.loads(json.dumps(inspect(['Accident'], [accident()])))
    assert context['supported']
    actors = {i: Actor(i, 0) for i in (3, 5)}
    [(name, data)] = decode_active_scenarios(context['active_scenarios'], actors.get)
    assert name == 'Accident' and data == [actors[3], actors[5], 'right', False, 1e9, 1e9, False]
    with pytest.raises(RuntimeError):
        decode_active_scenarios(context['active_scenarios'], {}.get)


def test_passed_beside_and_removed_obstacles(inspect):
    assert inspect(['Accident'], [accident()], ego_x=80.)['active_scenarios'] == []
    assert not inspect(['Accident'], [accident()], ego_x=45.)['supported']
    dead = accident()
    dead.other_actors[1].is_alive = False
    assert inspect(['Accident'], [dead])['active_scenarios'] == []


def test_obstacle_round_a_corner_is_still_ahead(inspect):
    route = [(NS(location=NS(x=float(x), y=0.)), None) for x in range(20)]
    route += [(NS(location=NS(x=20., y=float(y))), None) for y in range(20)]
    route += [(NS(location=NS(x=float(x), y=20.)), None) for x in range(20, -60, -1)]
    item = scenario('Accident', [Actor(2, -18, 20), Actor(3, -20, 20), Actor(4, -28, 20), Actor(5, -36, 20)],
                    _direction='right')
    context = inspect(['Accident'], [item], route=route)
    assert context['supported'] and context['active_scenarios'][0]['distance_ahead_m'] == 80


@pytest.mark.parametrize('side,expected', [(2, 'ParkedObstacle'), (-1, 'ParkedObstacleTwoWays')])
def test_parked_obstacle_name_follows_the_lane_not_the_label(inspect, side, expected):
    item = scenario('ParkedObstacleTwoWays', [Actor(2, 40), Actor(3, 42)], _direction='right',
                    _vehicle_wp=lane(1, left=lane(side)))
    [entry] = inspect(['ParkedObstacleTwoWays'], [item])['active_scenarios']
    assert entry['type'] == expected and entry['data'][0]['actor_id'] == 3 and entry['data'][1] is None


def test_remaining_entries(inspect):
    cones = [Actor(2, 40), Actor(3, 41, type_id='static.prop.trafficwarning'), Actor(4, 50), Actor(5, 60, type_id='static.prop.constructioncone'), Actor(6, 41)]
    cases = [
        (scenario('ConstructionObstacle', cones, _direction='left', _construction_wp=lane(1, right=lane(2))), [3, 5, 'left', False, 1e9, 1e9, False]),
        (scenario('VehicleOpensDoorTwoWays', [Actor(2, 40)], _direction='right', _parked_actor=Actor(2, 40)), [2, None, 'right', False, 1e9, 1e9, False]),
        (scenario('HazardAtSideLane', [Actor(2, 40), Actor(3, 50)]), [2, 3, False, 1e9, 1e9, False]),
        (scenario('YieldToEmergencyVehicle', [Actor(2, -100, z=-500)]), [2, None, False, 1e9, 1e9, False]),
        (scenario('InvadingTurn', [Actor(2, 60), Actor(3, 50), Actor(4, 40)], _true_offset=.5), [4, 2, .5])]
    for item, expected in cases:
        context = inspect([type(item).__name__], [item])
        assert context['supported'], context
        assert [v['actor_id'] if isinstance(v, dict) else v for v in context['active_scenarios'][0]['data']] == expected


def test_emergency_vehicle_already_ahead_gives_no_entry(inspect):
    item = scenario('YieldToEmergencyVehicle', [Actor(2, 30)])
    assert inspect(['YieldToEmergencyVehicle'], [item])['active_scenarios'] == []
