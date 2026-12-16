import importlib.util
import sys
import types
from pathlib import Path

import pytest


def load_module(monkeypatch):
    calls = []

    class Parent:
        def __init__(self, client, world, traffic_manager, actors, fixed_props_guard):
            self.client, self.world = client, world
            self.episode_id, self.actor_ids = world.id, {'ego': 1}
            self.guard, self.weather, self.state = fixed_props_guard, None, 'new'

        def capture(self):
            calls.append('tm_capture')
            self.state = 'ready'
            return self._check_world()[0]

        def restore(self):
            calls.append('tm_restore')
            return self._check_world()[0]

    walker_api = types.SimpleNamespace(
        validate_selection=lambda *args: None,
        capture=lambda *args: calls.append('walker_capture') or {'walker': 'saved'},
        decode=lambda slots: calls.append('decode') or slots,
        apply_controls=lambda *args: calls.append('control'),
        restore=lambda *args: calls.append('walker_restore'))
    modules = {
        'checkpoint_fixed_props': types.SimpleNamespace(validate_current=lambda *args: None),
        'checkpoint_live_vehicles': types.SimpleNamespace(check_settings=lambda world: None),
        'checkpoint_live_walkers': walker_api,
        'checkpoint_scenario_bundle': types.SimpleNamespace(get_weather=lambda world: 'clear'),
        'checkpoint_tm_same_episode': types.SimpleNamespace(SameEpisodeTrafficCheckpoint=Parent),
    }
    for name, module in modules.items():
        monkeypatch.setitem(sys.modules, name, module)
    path = Path(__file__).parents[1] / 'feedback_pipeline/diagnostic_tm_walker_checkpoint.py'
    spec = importlib.util.spec_from_file_location('diagnostic_tm_walker_test_module', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module, walker_api, calls


def setup(monkeypatch):
    module, api, calls = load_module(monkeypatch)
    vehicle = types.SimpleNamespace(id=1, type_id='vehicle.example')
    control = types.SimpleNamespace(direction=types.SimpleNamespace(x=1, y=0, z=0), speed=1, jump=False)
    walker = types.SimpleNamespace(id=2, type_id='walker.pedestrian.0001', get_control=lambda: control)
    snapshot = types.SimpleNamespace(frame=12, find=lambda actor_id: object())
    world = types.SimpleNamespace(id=10, get_snapshot=lambda: snapshot, get_actors=lambda: [vehicle, walker])
    client = types.SimpleNamespace(get_world=lambda: world)
    checkpoint = module.DiagnosticTrafficWalkerCheckpoint(client, world, None, {'ego': vehicle}, {},
                                                            walker, {}, '/tmp/helper', 2000)
    return checkpoint, world, api, calls


def test_capture_restore_order_and_failure_invalidation(monkeypatch):
    checkpoint, world, api, calls = setup(monkeypatch)
    assert checkpoint.capture() == 12
    assert checkpoint.restore() == 12
    assert calls == ['walker_capture', 'tm_capture', 'decode', 'tm_restore', 'control', 'walker_restore']
    api.restore = lambda *args: (_ for _ in ()).throw(RuntimeError('partial walker restore'))
    with pytest.raises(RuntimeError, match='partial walker restore'):
        checkpoint.restore()
    assert checkpoint.state == 'failed'
    with pytest.raises(RuntimeError, match='no usable checkpoint'):
        checkpoint.restore()


def test_rejects_untracked_sensor(monkeypatch):
    checkpoint, world, _, _ = setup(monkeypatch)
    original = world.get_actors
    world.get_actors = lambda: original() + [types.SimpleNamespace(id=3, type_id='sensor.camera.rgb')]
    with pytest.raises(RuntimeError, match='sensors'):
        checkpoint.capture()
    assert checkpoint.state == 'failed'
