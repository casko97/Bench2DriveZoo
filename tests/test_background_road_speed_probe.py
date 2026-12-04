import json
from types import SimpleNamespace

import pytest
from feedback_pipeline.background_road_speed_probe import capture_road_speed_inputs, build_road_speed_probe


class Location:
    def __init__(self, x=0, y=0, z=0):
        self.x, self.y, self.z = x, y, z


class Rotation:
    def __init__(self, pitch=0, yaw=0, roll=0):
        self.pitch, self.yaw, self.roll = pitch, yaw, roll


class Transform:
    def __init__(self, location, rotation):
        self.location, self.rotation = location, rotation


class Behavior:
    pass


carla = SimpleNamespace(Location=Location, Rotation=Rotation, Transform=Transform)


def make_inputs():
    behavior = Behavior()
    behavior._route = [SimpleNamespace(transform=Transform(Location(1, 2, 3), Rotation(4, 5, 6)))]
    behavior._route_index = 0
    behavior._ego_wp = SimpleNamespace(transform=Transform(Location(7, 8, 9), Rotation(10, 11, 12)))
    behavior._min_radius, behavior._max_radius = 30, 45
    behavior._scenario_junction_entry = True
    behavior._scenario_junction_entry_distance = 15
    behavior._ego_target_speed = 30
    return capture_road_speed_inputs(behavior, SimpleNamespace(id=42), Location(10, 20, 30), .8, 5)


def test_round_trip_builds_distinct_route_and_ego_transforms():
    state = json.loads(json.dumps(make_inputs()))
    ego = object()
    restored, location, multiplier, velocity = build_road_speed_probe(state, Behavior, carla, ego)
    assert (location.x, location.y, location.z, multiplier, velocity) == (10, 20, 30, .8, 5)
    assert restored._route[0].transform.location.x == 1
    assert restored._route[0].transform.rotation.yaw == 5
    assert restored._ego_wp.transform.location.x == 7
    assert restored._ego_actor is ego
    assert restored._actors_speed_perc == {}


@pytest.mark.parametrize('field,value', [
    ('version', True), ('source_actor_id', -1), ('junction_entry', 1),
    ('actor_location', [1, 2]), ('ego_velocity', float('nan')),
    ('route_transform', {'location': [1, 2, 3]}),
])
def test_rejects_malformed_snapshots(field, value):
    state = make_inputs()
    state[field] = value
    with pytest.raises(ValueError):
        build_road_speed_probe(state, Behavior, carla, object())
