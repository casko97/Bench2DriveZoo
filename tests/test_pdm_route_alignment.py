from types import SimpleNamespace

import pytest

from feedback_pipeline.pdm_route_alignment import align_controlled_route, assess_controlled_route, diagnostic_reanchor_index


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


def test_assessment_identifies_independent_rejection_reasons():
    gps = [(i, 'option') for i in range(40)]
    route = [(transform(i), 'option') for i in range(40)]
    result = assess_controlled_route(gps, route, transform(30, 2, yaw=180))
    assert result['usable'] is False
    assert result['rejection_reasons'] == ['distance_at_least_2m', 'heading_error_above_45deg',
                                           'fewer_than_20_remaining_waypoints']
    with pytest.raises(ValueError, match='distance_at_least_2m'):
        align_controlled_route(gps, route, transform(30, 2, yaw=180))


def test_diagnostic_reanchor_selects_nearest_near_suffix_start():
    points = [(index / 10., 0.) for index in range(700)]
    selection = diagnostic_reanchor_index(points, (47.5, 0.), (48., 2.13), 10)
    assert selection['suffix_start_index'] == 475
    assert selection['index'] == 480
    assert selection['distance_xy_m'] == pytest.approx(2.13)
    assert selection['search_start_index'] == 425
    assert selection['search_stop_index'] == 526


def test_diagnostic_reanchor_rejects_far_invalid_or_empty_input():
    points = [(index / 10., 0.) for index in range(700)]
    with pytest.raises(ValueError, match='outside diagnostic bounds'):
        diagnostic_reanchor_index(points, (47.5, 0.), (65., 0.), 10)
    with pytest.raises(ValueError):
        diagnostic_reanchor_index([], (0., 0.), (0., 0.), 10)
    with pytest.raises(ValueError):
        diagnostic_reanchor_index(points, (0., 0.), (float('nan'), 0.), 10)
