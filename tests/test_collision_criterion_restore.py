from types import SimpleNamespace

import pytest

from feedback_pipeline.collision_criterion_restore import (start_fresh_collision_criterion,
    select_original_collision_candidate, validate_fresh_collision_state)
from feedback_pipeline.scenario_tree_state_observation import observe_node_state


def test_fresh_collision_state_validation_rejects_prior_events():
    state = {'actor_id': 9, 'other_actor_id': None, 'other_actor_type': None, 'sensor_id': 12,
             'collision_id': None, 'collision_time': None, 'collision_location': None,
             'test_status': 'INIT', 'actual_value': 0., 'event_count': 0, 'terminate_on_failure': False}
    validate_fresh_collision_state(state)
    with pytest.raises(ValueError, match='prior collision'):
        validate_fresh_collision_state(dict(state, event_count=1))


def test_original_collision_selection_requires_frame_and_ego_alignment():
    import copy
    ego = {'id': 9, 'type': 'vehicle.test', 'role': 'hero',
           'transform': {'location': [1., 2., 3.], 'rotation': [0., 0., 0.]},
           'velocity': [1., 0., 0.], 'angular_velocity': [0., 0., 0.]}
    world = {'frame': 10, 'end_frame': 10, 'ego_id': 9, 'actors': [ego], 'failures': []}
    state = {'actor_id': 9}
    node = {'type': 'srunner.scenariomanager.scenarioatomics.atomic_criteria.CollisionTest',
            'status': 'RUNNING', 'state_observation': {'status': 'partial', 'state': state}}
    inv = {'start_frame': 10, 'end_frame': 10, 'same_frame': True, 'matches_candidate_frame': True,
           'errors': [], 'truncated': False, 'nodes': [node]}
    bundle = {'candidate_frame': 10, 'preflight': {'candidate_frame': 10, 'scenario_tree_inventory': inv},
              'ticks': [{'frame': 10, 'world': world}]}
    replay = copy.deepcopy(world)
    replay['actors'][0]['id'] = replay['ego_id'] = 19
    assert select_original_collision_candidate(bundle, replay) == state
    replay['actors'][0]['velocity'][0] += 1
    with pytest.raises(ValueError, match='motion differs'):
        select_original_collision_candidate(bundle, replay)
    inv['same_frame'] = False
    with pytest.raises(ValueError, match='not frame aligned'):
        select_original_collision_candidate(bundle, world)


@pytest.mark.parametrize('method_style', [False, True])
def test_fresh_collision_callback_records_event_and_rejects_prior_history(monkeypatch, method_style):
    carla = pytest.importorskip('carla')
    py_trees = pytest.importorskip('py_trees')
    provider = pytest.importorskip('srunner.scenariomanager.carla_data_provider').CarlaDataProvider
    criteria = pytest.importorskip('srunner.scenariomanager.scenarioatomics.atomic_criteria')
    class Sensor:
        type_id = 'sensor.other.collision'
        def __init__(self, parent):
            self.id, self.parent, self.is_listening, self.callback = 700 + parent.id, parent, False, None
        def listen(self, callback):
            self.callback, self.is_listening = callback, (lambda: True) if method_style else True
    class World:
        def get_snapshot(self):
            return SimpleNamespace(frame=42)
        def get_blueprint_library(self):
            return SimpleNamespace(find=lambda name: name)
        def spawn_actor(self, blueprint, transform, attach_to):
            assert blueprint == 'sensor.other.collision'
            return Sensor(attach_to)
    world = World()
    monkeypatch.setattr(provider, 'get_world', staticmethod(lambda: world))
    monkeypatch.setattr(provider, 'get_location', staticmethod(lambda actor: carla.Location(x=3)))
    monkeypatch.setattr(provider, 'get_velocity', staticmethod(lambda actor: 2.0))
    monkeypatch.setattr(criteria.GameTime, 'get_time', staticmethod(lambda: 1.0))
    monkeypatch.setattr(criteria.GameTime, 'get_frame', staticmethod(lambda: 42))
    source = criteria.CollisionTest(SimpleNamespace(id=9))
    source.initialise()
    kind = 'srunner.scenariomanager.scenarioatomics.atomic_criteria.CollisionTest'
    state = observe_node_state(source, kind)['state']
    target = criteria.CollisionTest(SimpleNamespace(id=19))
    result = start_fresh_collision_criterion(target, state, source_path=criteria.__file__,
        actor_mapping={9: 19}, world=world, running_status=py_trees.common.Status.RUNNING)
    assert result['training_ready'] is False
    target._collision_sensor.callback(SimpleNamespace(other_actor=SimpleNamespace(id=0, type_id='static.static')))
    assert len(target.events) == 1 and target.events[0].get_type() == criteria.TrafficEventType.COLLISION_STATIC
    prior = dict(state, collision_time=1.0, event_count=1, actual_value=1.0)
    fresh = criteria.CollisionTest(SimpleNamespace(id=19))
    with pytest.raises(ValueError, match='prior collision'):
        start_fresh_collision_criterion(fresh, prior, source_path=criteria.__file__,
            actor_mapping={9: 19}, world=world, running_status=py_trees.common.Status.RUNNING)
    assert fresh._collision_sensor is None
