import math
from types import SimpleNamespace
import pytest
from feedback_pipeline.controlled_navigation_capture import ControlledNavigationCapture, forward_speed


def vector(x, y, z):
    return SimpleNamespace(x=x, y=y, z=z)


def transform():
    return SimpleNamespace(location=vector(1., 2., 3.), rotation=SimpleNamespace(pitch=0., yaw=90., roll=0.))


class Blueprint:
    def __init__(self):
        self.attrs = {}
    def set_attribute(self, key, value):
        self.attrs[key] = value


class Sensor:
    def __init__(self, attrs):
        self.attributes = dict(attrs)
    def listen(self, callback):
        self.callback = callback
    def stop(self):
        pass
    def destroy(self):
        pass


class World:
    def __init__(self):
        self.sensors = []
        self.actor_snapshot = SimpleNamespace(get_velocity=lambda: vector(0., 4., 0.), get_transform=transform)
        self.snapshot = SimpleNamespace(frame=5, timestamp=SimpleNamespace(elapsed_seconds=.25),
                                        find=lambda ident: self.actor_snapshot)
    def get_blueprint_library(self):
        return SimpleNamespace(find=lambda name: Blueprint())
    def spawn_actor(self, bp, *args, **kwargs):
        sensor = Sensor(bp.attrs)
        self.sensors.append(sensor)
        return sensor
    def get_snapshot(self):
        return self.snapshot


def make_capture():
    world = World()
    ego = SimpleNamespace(id=7, get_velocity=lambda: vector(0., 4., 0.), get_transform=transform)
    carla = SimpleNamespace(Location=lambda **kwargs: kwargs, Rotation=lambda **kwargs: kwargs,
                            Transform=lambda *args: args)
    config = {'transform': {'x': -1.4, 'y': 0., 'z': 0., 'pitch': 0., 'yaw': 0., 'roll': 0.},
              'gnss': {'blueprint': 'gps', 'attributes': {'noise_seed': '0'}},
              'imu': {'blueprint': 'imu', 'attributes': {'noise_seed': '1'}}}
    return world, ControlledNavigationCapture(world, ego, carla, config)


def emit(world, latitude=1.):
    common = {'frame': 5, 'timestamp': .25, 'transform': transform()}
    world.sensors[0].callback(SimpleNamespace(**common, latitude=latitude, longitude=2., altitude=3.))
    world.sensors[1].callback(SimpleNamespace(**common, accelerometer=vector(1., 2., 3.),
                                              gyroscope=vector(4., 5., 6.), compass=.3))


def test_navigation_observations_and_snapshot_speed(tmp_path):
    world, capture = make_capture()
    emit(world)
    capture.observe(world.snapshot, 'prefix')
    row = capture.finish(tmp_path / 'navigation.json')['frames'][0]
    assert row['GPS']['values'] == [1., 2., 3.]
    assert row['speed_mps'] == pytest.approx(4.)
    assert row['snapshot_speed_mps'] == pytest.approx(4.)
    assert forward_speed(vector(1., 0., 0.), SimpleNamespace(pitch=0., yaw=180.)) == pytest.approx(-1.)


def test_conflicting_target_measurements_fail_closed(tmp_path):
    world, capture = make_capture()
    emit(world)
    capture.observe(world.snapshot, 'prefix')
    emit(world, latitude=1.5)
    with pytest.raises(RuntimeError, match='conflicting'):
        capture.finish(tmp_path / 'navigation.json')
    assert not (tmp_path / 'navigation.json').exists()
