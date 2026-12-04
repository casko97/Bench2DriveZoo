import json
import threading
from types import SimpleNamespace

import pytest
from feedback_pipeline.provider_cache_probe import capture_provider_cache, restore_provider_cache


class Actor:
    def __init__(self, ident):
        self.id = ident


class Location:
    def __init__(self, x=0, y=0, z=0):
        self.x, self.y, self.z = x, y, z


class Rotation:
    def __init__(self, pitch=0, yaw=0, roll=0):
        self.pitch, self.yaw, self.roll = pitch, yaw, roll


class Transform:
    def __init__(self, location, rotation):
        self.location, self.rotation = location, rotation


carla = SimpleNamespace(Location=Location, Rotation=Rotation, Transform=Transform)


def provider():
    a, b = Actor(1), Actor(2)
    return SimpleNamespace(_lock=threading.Lock(), _actor_velocity_map={a: 5., b: 9.},
        _actor_location_map={a: Location(1, 2, 3), b: None},
        _actor_transform_map={a: Transform(Location(4, 5, 6), Rotation(7, 8, 9)), b: None}), a, b


def test_capture_and_restore_distinct_cached_values_and_none():
    source, a, b = provider()
    state = json.loads(json.dumps(capture_provider_cache(source, [a.id, b.id])))
    target, x, y = provider()
    restore_provider_cache(target, state, {1: y, 2: x}, carla)
    assert target._actor_velocity_map[y] == 5.
    assert target._actor_location_map[y].x == 1
    assert target._actor_transform_map[y].location.x == 4
    assert target._actor_transform_map[y].rotation.yaw == 8
    assert target._actor_velocity_map[x] == 9.
    assert target._actor_location_map[x] is None
    assert target._actor_transform_map[x] is None


@pytest.mark.parametrize('bad', ['mapping', 'alias', 'missing_target', 'invalid_value', 'ambiguous'])
def test_validation_failure_does_not_partially_update(bad):
    source, a, b = provider()
    state = capture_provider_cache(source, [a.id, b.id])
    target, x, y = provider()
    mapping = {1: x, 2: y}
    if bad == 'mapping':
        del mapping[2]
    elif bad == 'alias':
        mapping[2] = x
    elif bad == 'missing_target':
        del target._actor_transform_map[y]
    elif bad == 'invalid_value':
        state['actors'][1]['velocity'] = float('nan')
    else:
        target._actor_location_map[Actor(x.id)] = None
    before = dict(target._actor_velocity_map)
    with pytest.raises(ValueError):
        restore_provider_cache(target, state, mapping, carla)
    assert target._actor_velocity_map == before
    assert target._actor_location_map[x].x == 1


def test_capture_rejects_missing_or_duplicate_ids():
    source, a, _ = provider()
    with pytest.raises(ValueError, match='duplicate'):
        capture_provider_cache(source, [a.id, a.id])
    with pytest.raises(ValueError, match='missing'):
        capture_provider_cache(source, [999])
