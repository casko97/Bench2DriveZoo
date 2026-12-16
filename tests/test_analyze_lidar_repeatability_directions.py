import numpy as np
import pytest

from scripts.analyze_lidar_repeatability_directions import compare


def test_same_direction_different_hit_distance_is_detected():
    source = np.array([[2, 0, 0, 1], [0, 2, 0, 1]], dtype=np.float32)
    target = np.array([[4, 0, 0, 1], [0, 2, 0, 1]], dtype=np.float32)
    result = compare(source, target)
    assert result['unmatched_over_10cm'] == 1
    assert result['fraction_unmatched_with_direction_within_0_01_degree'] == 1
    assert result['median_absolute_range_difference_m_for_close_directions'] == pytest.approx(2)
    assert result['fraction_target_closer_for_close_directions'] == 0


def test_empty_or_zero_length_ray_is_rejected():
    points = np.array([[1, 0, 0, 1]], dtype=np.float32)
    with pytest.raises(ValueError):
        compare(np.empty((0, 4), dtype=np.float32), points)
    with pytest.raises(ValueError):
        compare(points, np.zeros((1, 4), dtype=np.float32))
