from types import SimpleNamespace

import pytest

from feedback_pipeline.pdm_route_alignment import align_controlled_route


def transform(x, y=0., z=0., yaw=0.):
    return SimpleNamespace(location=SimpleNamespace(x=x, y=y, z=z), rotation=SimpleNamespace(yaw=yaw))


def test_aligns_paired_route_to_moving_ego():
    gps = [(i, 'option') for i in range(40)]
    route = [(transform(i), 'option') for i in range(40)]
    selected_gps, selected_route, evidence = align_controlled_route(gps, route, transform(4.3, .1))
    assert selected_gps == gps[4:] and selected_route == route[4:]
    assert evidence['removed_waypoints'] == 4
    assert evidence['original_start_distance_m'] > 2.
    assert evidence['aligned_start_distance_m'] < 2.


@pytest.mark.parametrize('ego', [transform(4, 3), transform(4, yaw=180), transform(30), transform(float('nan'))])
def test_rejects_unusable_controlled_start(ego):
    gps = [(i, 'option') for i in range(40)]
    route = [(transform(i), 'option') for i in range(40)]
    with pytest.raises(ValueError):
        align_controlled_route(gps, route, ego)
