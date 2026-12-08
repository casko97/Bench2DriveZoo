from types import SimpleNamespace
import copy

import pytest
from feedback_pipeline.controlled_root_bootstrap import make_bootstrap, restore_route, validate_bootstrap


def transform(x):
    return SimpleNamespace(location=SimpleNamespace(x=float(x), y=0., z=1.),
                           rotation=SimpleNamespace(pitch=0., yaw=90., roll=0.))


def fixture():
    route = [(transform(i), None) for i in range(13)]
    registry = [('a', route[0][0].location), ('b', route[2][0].location), ('c', route[4][0].location)]
    value = make_bootstrap(map_name='Town02', tm_seed=0, weather={}, fixed_props=[], identity={},
        actor_attributes={'expert': {}, 'traffic': {}, 'traffic_new': {}}, route=route, registry=registry)
    return value, route, registry


def test_controlled_route_and_registry_round_trip_independent_of_source():
    value, source, registry = fixture()
    route, restored = restore_route(value, lambda row: SimpleNamespace(
        location=SimpleNamespace(**{key: row[key] for key in ('x', 'y', 'z')}),
        rotation=SimpleNamespace(**{key: row[key] for key in ('pitch', 'yaw', 'roll')})))
    assert route[2][0] is not source[2][0]
    assert [(name, loc.x, loc.y, loc.z) for name, loc in restored] == [
        (name, loc.x, loc.y, loc.z) for name, loc in registry]
    assert route[0][0].rotation.yaw == 90.


@pytest.mark.parametrize('kind', ['route', 'index', 'duplicate', 'actor', 'seed'])
def test_bootstrap_rejects_unsupported_inputs(kind):
    value, _, _ = fixture()
    value = copy.deepcopy(value)
    if kind == 'route':
        value['route'][0]['x'] = float('nan')
    elif kind == 'index':
        value['registry'][0]['route_index'] = 99
    elif kind == 'duplicate':
        value['registry'][1]['name'] = value['registry'][0]['name']
    elif kind == 'actor':
        del value['actor_attributes']['traffic']
    else:
        value['tm_seed'] = 9
    with pytest.raises(ValueError):
        validate_bootstrap(value)
