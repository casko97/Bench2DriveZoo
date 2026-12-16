import pytest
from feedback_pipeline.benchmark_route_geometry import inspect_route_geometry


def rows(points):
    return [{'location': {'x': x, 'y': y, 'z': z}} for x, y, z in points]


def test_segment_projection_reports_distance_progress_and_heading():
    result = inspect_route_geometry(rows([(0, 0, 0), (10, 0, 0), (20, 0, 0)]), (4, 3, 1), 0)
    assert result['closest']['segment_index'] == 0
    assert result['closest']['progress_m'] == pytest.approx(4)
    assert result['closest']['lateral_distance_m'] == pytest.approx(3)
    assert result['closest']['vertical_difference_m'] == pytest.approx(1)
    assert result['remaining_route_m'] == pytest.approx(16)
    assert not result['ambiguous']


def test_route_revisiting_same_place_is_ambiguous():
    result = inspect_route_geometry(rows([(0, 0, 0), (20, 0, 0), (20, 1, 0), (0, 1, 0)]), (5, .5, 0), 0)
    assert result['ambiguous']
    assert result['competing_segments'][0]['heading_error_degrees'] == pytest.approx(180)


def test_zero_length_and_invalid_points():
    with pytest.raises(ValueError):
        inspect_route_geometry(rows([(0, 0, 0), (0, 0, 1)]), (0, 0, 0), 0)
    with pytest.raises(ValueError):
        inspect_route_geometry(rows([(0, 0, 0), (1, 0, 0)]), (float('nan'), 0, 0), 0)


def test_distance_beyond_the_route_end_is_reported():
    route = rows([(0, 0, 0), (10, 0, 0), (20, 0, 0)])
    assert inspect_route_geometry(route, (26, 1, 0), 0)['closest']['beyond_route_end_m'] == pytest.approx(6)
    assert inspect_route_geometry(route, (12, 1, 0), 0)['closest']['beyond_route_end_m'] == 0
