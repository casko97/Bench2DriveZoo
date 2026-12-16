from types import SimpleNamespace

import pytest

from feedback_pipeline.scenario_tree_state_observation import observe_node_state
from feedback_pipeline.route_completion_restore import (restore_in_progress_route_completion,
    select_replay_route_completion, select_replay_criterion)


def test_select_completion_requires_same_trace_and_ego():
    actor = {'id': 7, 'type': 'vehicle.test', 'role': 'hero',
             'transform': {'location': [1., 2., 3.], 'rotation': [0., 0., 0.]},
             'velocity': [1., 0., 0.], 'angular_velocity': [0., 0., 0.]}
    world = {'frame': 10, 'end_frame': 10, 'ego_id': 7, 'actors': [actor], 'failures': []}
    state = {'actor_id': 7}
    node = {'type': 'srunner.scenariomanager.scenarioatomics.atomic_criteria.RouteCompletionTest',
            'status': 'RUNNING', 'state_observation': {'status': 'partial', 'state': state}}
    records = [{'kind': 'replay_scenario_tree', 'source_frame': 100, 'frame': 10,
                'inventory': {'truncated': False, 'errors': [], 'same_frame': True,
                              'matches_candidate_frame': True, 'nodes': [node]}}]
    settings = {'control_replay_source_sha256': 'source'}
    assert select_replay_route_completion(records, [world], settings, source_sha256='source',
                                           source_frame=100, reference_frame=world) == state
    with pytest.raises(ValueError, match='source differs'):
        select_replay_route_completion(records, [world], settings, source_sha256='other',
                                        source_frame=100, reference_frame=world)
    wrong = dict(world, actors=[dict(actor, velocity=[2., 0., 0.])])
    with pytest.raises(ValueError, match='ego motion differs'):
        select_replay_route_completion(records, [world], settings, source_sha256='source',
                                        source_frame=100, reference_frame=wrong)
    node['type'] = 'srunner.scenariomanager.scenarioatomics.atomic_criteria.InRouteTest'
    assert select_replay_criterion(records, [world], settings, source_sha256='source',
                                   source_frame=100, reference_frame=world, criterion='InRouteTest') == state
    with pytest.raises(ValueError, match='unsupported replay criterion'):
        select_replay_criterion(records, [world], settings, source_sha256='source',
                                source_frame=100, reference_frame=world, criterion='RunningRedLightTest')


def test_observes_actual_route_criterion_without_changing_it(monkeypatch):
    carla = pytest.importorskip('carla')
    provider = pytest.importorskip('srunner.scenariomanager.carla_data_provider').CarlaDataProvider
    criteria = pytest.importorskip('srunner.scenariomanager.scenarioatomics.atomic_criteria')
    monkeypatch.setattr(provider, 'get_map', staticmethod(lambda: object()))
    monkeypatch.setattr(provider, 'get_location', staticmethod(lambda actor: actor.get_location()))
    actor = SimpleNamespace(id=9, get_location=lambda: carla.Location(x=12))
    route = [(carla.Transform(carla.Location(x=x)), None) for x in (0, 10, 20)]
    node = criteria.RouteCompletionTest(actor, route)
    node.update()
    kind = 'srunner.scenariomanager.scenarioatomics.atomic_criteria.RouteCompletionTest'
    observed = observe_node_state(node, kind)
    assert observed['status'] == 'partial'
    state = observed['state']
    assert state['actor_id'] == 9 and state['route_index'] == 1 and state['route_length'] == 3
    assert state['actual_value'] == 50 and state['event']['route_completed'] == 50
    assert node._index == 1 and len(node.events) == 1
    node._route_accum_perc[1] = float('nan')
    assert observe_node_state(node, kind)['status'] == 'error'


def test_restored_completion_criterion_tracks_source_and_rejects_bad_route(monkeypatch):
    carla = pytest.importorskip('carla')
    provider = pytest.importorskip('srunner.scenariomanager.carla_data_provider').CarlaDataProvider
    criteria = pytest.importorskip('srunner.scenariomanager.scenarioatomics.atomic_criteria')
    monkeypatch.setattr(provider, 'get_map', staticmethod(lambda: object()))
    monkeypatch.setattr(provider, 'get_location', staticmethod(lambda actor: actor.get_location()))
    position = {'x': 12}
    def actor(ident):
        return SimpleNamespace(id=ident, get_location=lambda: carla.Location(x=position['x']))
    route = [(carla.Transform(carla.Location(x=x)), None) for x in (0, 10, 20, 30)]
    source, target = criteria.RouteCompletionTest(actor(9), route), criteria.RouteCompletionTest(actor(19), route)
    source.update()
    kind = 'srunner.scenariomanager.scenarioatomics.atomic_criteria.RouteCompletionTest'
    state = observe_node_state(source, kind)['state']
    bad = dict(state, route_transform_sha256='0' * 64)
    with pytest.raises(ValueError, match='route differs'):
        restore_in_progress_route_completion(target, bad, source_path=criteria.__file__, actor_mapping={9: 19})
    assert target._index == 0 and target.actual_value == 0
    restored = restore_in_progress_route_completion(target, state, source_path=criteria.__file__, actor_mapping={9: 19})
    assert restored['training_ready'] is False
    position['x'] = 22
    source.update()
    target.update()
    left, right = observe_node_state(source, kind)['state'], observe_node_state(target, kind)['state']
    left.pop('actor_id')
    right.pop('actor_id')
    assert left == right and left['route_index'] == 2
