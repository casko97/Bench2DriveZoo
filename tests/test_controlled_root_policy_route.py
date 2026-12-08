import copy
from types import SimpleNamespace

import pytest
from feedback_pipeline.controlled_root_policy_route import make_policy_route, validate_policy_route, align_policy_route


def points():
    return [{'gps': {'lat': float(i) / 1000, 'lon': 0., 'z': 0.}, 'road_option': 4,
             'location': {'x': i * .5, 'y': 0., 'z': 0.},
             'rotation': {'pitch': 0., 'yaw': 0., 'roll': 0.}} for i in range(25)]


def transform(location, rotation):
    return SimpleNamespace(location=SimpleNamespace(**location), rotation=SimpleNamespace(**rotation))


def test_policy_route_is_independent_and_aligns_to_selected_ego():
    source = points()
    route = make_policy_route(source)
    source[0]['location']['x'] = 999.
    ego = transform({'x': 1., 'y': 0., 'z': 0.}, {'pitch': 0., 'yaw': 0., 'roll': 0.})
    gps, world, evidence = align_policy_route(route, ego, transform, lambda value: value)
    assert len(gps) == len(world) == 23 and evidence['removed_waypoints'] == 2
    assert evidence['aligned_start_distance_m'] == 0.
    assert 'not a recovered benchmark route' in route['scope']


@pytest.mark.parametrize('bad', ['short', 'option', 'coordinate', 'heading'])
def test_policy_route_rejects_bad_data_or_unaligned_ego(bad):
    route = make_policy_route(points())
    if bad == 'short':
        route['points'] = route['points'][:19]
    elif bad == 'option':
        route['points'][0]['road_option'] = 0
    elif bad == 'coordinate':
        route['points'][0]['gps']['lat'] = float('nan')
    if bad != 'heading':
        with pytest.raises(ValueError):
            validate_policy_route(route)
    else:
        ego = transform({'x': 0., 'y': 0., 'z': 0.}, {'pitch': 0., 'yaw': 90., 'roll': 0.})
        with pytest.raises(ValueError, match='not aligned'):
            align_policy_route(copy.deepcopy(route), ego, transform, lambda value: value)
