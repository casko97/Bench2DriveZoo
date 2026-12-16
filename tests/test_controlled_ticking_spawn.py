import copy
from types import SimpleNamespace

import pytest

from feedback_pipeline.controlled_ticking_spawn import execute_ego_spawn, project_ego_spawn


def rows():
    request = {'model': 'vehicle.lincoln.mkz_2020', 'rolename': 'hero', 'tick': True,
               'random_location': False, 'autopilot': False,
               'spawn_point': {'location': [1., 2., .5], 'rotation': [0., 90., 0.]}}
    blueprint = {'id': request['model'], 'attributes': [{'id': 'role_name', 'value': 'hero', 'modifiable': True}]}
    return [
        {'kind': 'spawn_recipe_begin', 'call_id': 0, 'frame': 14, 'sequence': 0, 'request': request},
        {'kind': 'spawn_blueprint_resolved', 'call_id': 0, 'frame': 14, 'sequence': 1, 'blueprint': blueprint},
        {'kind': 'spawn_recipe_end', 'call_id': 0, 'frame': 15, 'sequence': 2, 'error': None,
         'actor': {'id': 285, 'type': request['model'], 'attributes': {'role_name': 'hero'}}},
    ]


def test_tick_occurs_after_spawn_and_before_registration():
    plan = project_ego_spawn(rows())
    state, calls = {'frame': 100}, []
    actor = SimpleNamespace(id=777, type_id='vehicle.lincoln.mkz_2020', attributes={'role_name': 'hero'})
    def prepare(description):
        calls.append('prepare')
        return description, object()
    def spawn(_, point):
        calls.append(('spawn', point))
        return actor
    def tick():
        calls.append('tick')
        state['frame'] += 1
    def register(value, point):
        calls.append(('register', value.id, point))
    result = execute_ego_spawn(plan, frame=lambda: state['frame'], prepare_blueprint=prepare,
                               spawn_raw=spawn, tick=tick, register=register)
    assert calls == ['prepare', ('spawn', {'location': [1., 2., .7], 'rotation': [0., 90., 0.]}),
                     'tick', ('register', 777, {'location': [1., 2., .5], 'rotation': [0., 90., 0.]})]
    assert result['source_actor_id'] == 285 and result['target_after_frame'] == 101
    assert result['training_ready'] is False


def test_rejects_bad_evidence_and_blueprint_before_spawn():
    source = rows()
    source[-1]['frame'] = 16
    with pytest.raises(ValueError, match='frame or order'):
        project_ego_spawn(source)
    plan = project_ego_spawn(rows())
    touched = []
    bad = copy.deepcopy(plan)
    bad['request']['tick'] = False
    with pytest.raises(ValueError):
        execute_ego_spawn(bad, frame=lambda: 1, prepare_blueprint=lambda x: (x, None),
                          spawn_raw=lambda *x: touched.append('spawn'), tick=lambda: None, register=lambda *x: None)
    assert not touched
    with pytest.raises(ValueError, match='blueprint differs'):
        execute_ego_spawn(plan, frame=lambda: 1, prepare_blueprint=lambda x: ({}, None),
                          spawn_raw=lambda *x: touched.append('spawn'), tick=lambda: None, register=lambda *x: None)
    assert not touched


def test_failed_spawn_does_not_tick_or_register():
    calls = []
    with pytest.raises(RuntimeError, match='spawn failed'):
        execute_ego_spawn(project_ego_spawn(rows()), frame=lambda: 1,
                          prepare_blueprint=lambda b: (b, None), spawn_raw=lambda *x: None,
                          tick=lambda: calls.append('tick'), register=lambda *x: calls.append('register'))
    assert not calls


def test_unexpected_frame_advancement_stops_before_registration():
    state, calls = {'frame': 10}, []
    actor = SimpleNamespace(id=777, type_id='vehicle.lincoln.mkz_2020', attributes={'role_name': 'hero'})
    def tick():
        state['frame'] += 2
    with pytest.raises(RuntimeError, match='unexpected tick advancement'):
        execute_ego_spawn(project_ego_spawn(rows()), frame=lambda: state['frame'],
                          prepare_blueprint=lambda b: (b, None), spawn_raw=lambda *x: actor,
                          tick=tick, register=lambda *x: calls.append('registered'))
    assert not calls


def test_probe_accepts_carla_float_rounding_only_for_synchronous_20hz():
    pytest.importorskip('carla')
    pytest.importorskip('srunner.scenariomanager.carla_data_provider')
    from scripts.probe_controlled_ticking_spawn import synchronous_20hz
    assert synchronous_20hz(SimpleNamespace(synchronous_mode=True, fixed_delta_seconds=.050000000745))
    assert not synchronous_20hz(SimpleNamespace(synchronous_mode=False, fixed_delta_seconds=.05))
    assert not synchronous_20hz(SimpleNamespace(synchronous_mode=True, fixed_delta_seconds=None))
    assert not synchronous_20hz(SimpleNamespace(synchronous_mode=True, fixed_delta_seconds=.1))


def test_probe_wires_provider_and_controlled_paths_in_fresh_worlds(tmp_path, monkeypatch):
    pytest.importorskip('carla')
    pytest.importorskip('srunner.scenariomanager.carla_data_provider')
    import json
    import sys
    from scripts import probe_controlled_ticking_spawn as probe

    plan = project_ego_spawn(rows())
    worlds, events = [], []

    class World:
        def __init__(self):
            self.frame = 10
            self.actor = None
            self.settings = SimpleNamespace(synchronous_mode=True, fixed_delta_seconds=.050000000745)
        def get_settings(self):
            return self.settings
        def apply_settings(self, settings):
            self.settings = settings
        def get_snapshot(self):
            return SimpleNamespace(frame=self.frame)
        def try_spawn_actor(self, blueprint, point):
            events.append(('spawn', point['location'][2]))
            self.actor = SimpleNamespace(id=777 + len(worlds), type_id=plan['blueprint']['id'],
                                         attributes={'role_name': 'hero'})
            return self.actor
        def tick(self):
            events.append('tick')
            self.frame += 1
        def get_actor(self, actor_id):
            return self.actor if self.actor.id == actor_id else None

    class Client:
        def __init__(self, host, port):
            self.initial = World()
        def set_timeout(self, value):
            pass
        def get_server_version(self):
            return 'test-server'
        def get_world(self):
            return self.initial
        def load_world(self, town, reset_settings):
            assert town == 'Town02' and reset_settings is False
            world = World()
            worlds.append(world)
            return world

    class Provider:
        _carla_actor_pool = {}
        @staticmethod
        def create_blueprint(*args, **kwargs):
            return None
        @staticmethod
        def set_client(client):
            pass
        @classmethod
        def set_world(cls, world):
            cls.world = world
        @classmethod
        def register_actor(cls, actor, point):
            events.append(('register', point['location'][2]))
        @classmethod
        def request_new_actor(cls, model, point, **kwargs):
            bp = cls.create_blueprint(model)
            lifted = copy.deepcopy(point)
            lifted['location'][2] += .2
            actor = cls.world.try_spawn_actor(bp, lifted)
            cls.world.tick()
            cls._carla_actor_pool[actor.id] = actor
            cls.register_actor(actor, point)
            return actor
        @classmethod
        def cleanup(cls):
            cls._carla_actor_pool = {}

    source = tmp_path / 'trace.jsonl'
    source.write_text('fixture')
    output = tmp_path / 'report.json'
    monkeypatch.setattr(probe.carla, 'Client', Client)
    monkeypatch.setattr(probe, 'CarlaDataProvider', Provider)
    monkeypatch.setattr(probe, 'read_trace', lambda _: (rows(), [], {'map': 'Town02', 'synchronous_mode': True,
                                                                      'fixed_delta_seconds': .05}))
    monkeypatch.setattr(probe, 'prepare', lambda world, spec: (copy.deepcopy(spec), object()))
    monkeypatch.setattr(probe, 'transform', lambda point: point)
    monkeypatch.setattr(probe, 'observe', lambda world, actor: {
        'location': [0., 0., 0.], 'rotation': [0., 0., 0.], 'velocity': [0., 0., 0.],
        'angular_velocity': [0., 0., 0.], 'acceleration': [0., 0., 0.],
        'control': {}, 'provider': {}, 'type': actor.type_id, 'attributes': actor.attributes})
    monkeypatch.setattr(sys, 'argv', ['probe', '--port', '41000', '--source-trace', str(source),
                                     '--output', str(output), '--confirm-dedicated-server'])
    probe.main()
    report = json.loads(output.read_text())
    assert len(worlds) == 2 and worlds[0] is not worlds[1]
    assert events == [('spawn', .7), 'tick', ('register', .5)] * 2
    assert report['comparison']['exact'] and report['attributes_equal']
    assert report['training_ready'] is False


def test_probe_rejects_wrong_map_before_contacting_server(tmp_path, monkeypatch):
    pytest.importorskip('carla')
    pytest.importorskip('srunner.scenariomanager.carla_data_provider')
    import sys
    from scripts import probe_controlled_ticking_spawn as probe
    source, output = tmp_path / 'trace', tmp_path / 'report.json'
    source.write_text('fixture')
    monkeypatch.setattr(probe, 'read_trace', lambda _: (rows(), [], {'map': 'Town01', 'synchronous_mode': True,
                                                                      'fixed_delta_seconds': .05}))
    contacted = []
    monkeypatch.setattr(probe.carla, 'Client', lambda *args: contacted.append(args))
    monkeypatch.setattr(sys, 'argv', ['probe', '--port', '41000', '--source-trace', str(source),
                                     '--output', str(output), '--confirm-dedicated-server'])
    with pytest.raises(ValueError, match='Town02'):
        probe.main()
    assert not contacted and not output.exists()
