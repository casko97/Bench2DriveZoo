from types import SimpleNamespace

import pytest

from feedback_pipeline.in_route_restore import restore_fresh_in_route_criterion
from feedback_pipeline.scenario_tree_state_observation import observe_node_state


def test_real_in_route_restore_advances_and_rejects_prior_deviation(monkeypatch):
    carla = pytest.importorskip('carla')
    py_trees = pytest.importorskip('py_trees')
    provider = pytest.importorskip('srunner.scenariomanager.carla_data_provider').CarlaDataProvider
    criteria = pytest.importorskip('srunner.scenariomanager.scenarioatomics.atomic_criteria')
    monkeypatch.setattr(provider, 'get_world', staticmethod(lambda: object()))
    monkeypatch.setattr(provider, 'get_location', staticmethod(lambda actor: actor.get_location()))
    position = {'location': carla.Location(x=12)}
    def actor(ident):
        return SimpleNamespace(id=ident, get_location=lambda: position['location'])
    route = [(carla.Transform(carla.Location(x=x)), None) for x in (0, 10, 20, 30)]
    board = py_trees.blackboard.Blackboard()
    board.set('InRoute', True, overwrite=True)
    source, target = criteria.InRouteTest(actor(9), route), criteria.InRouteTest(actor(19), route)
    source.update()
    kind = 'srunner.scenariomanager.scenarioatomics.atomic_criteria.InRouteTest'
    state = observe_node_state(source, kind)['state']
    bad = dict(state, route_transform_sha256='0' * 64)
    with pytest.raises(ValueError, match='route differs'):
        restore_fresh_in_route_criterion(target, bad, source_path=criteria.__file__, actor_mapping={9: 19}, board=board)
    assert target._current_index == 0
    result = restore_fresh_in_route_criterion(target, state, source_path=criteria.__file__, actor_mapping={9: 19}, board=board)
    assert result['training_ready'] is False
    position['location'] = carla.Location(x=22)
    source.update()
    target.update()
    left, right = observe_node_state(source, kind)['state'], observe_node_state(target, kind)['state']
    left.pop('actor_id')
    right.pop('actor_id')
    assert left == right and left['route_index'] == 2
    position['location'] = carla.Location(x=1000)
    source.update()
    prior = observe_node_state(source, kind)['state']
    assert prior['event_count'] == 1 and prior['in_route_blackboard']['value'] is False
    with pytest.raises(ValueError, match='prior deviation'):
        restore_fresh_in_route_criterion(target, prior, source_path=criteria.__file__, actor_mapping={9: 19}, board=board)
