import math
import pytest

from feedback_pipeline.gnss_noise_diagnostic import residual_stddev, zero_origin_geolocation


def test_zero_origin_carla_coordinates_and_noise_units():
    assert zero_origin_geolocation([0, 0, 3]) == pytest.approx([0, 0, 3], abs=1e-12)
    latitude, longitude, altitude = zero_origin_geolocation([math.pi * 6378137 / 180, 0, 2])
    assert (latitude, longitude, altitude) == pytest.approx((0, 1, 2), abs=1e-12)
    assert zero_origin_geolocation([0, 100, 0])[0] < 0
    assert residual_stddev([0.000005, -0.00001, 0.000015], [0, 0, 0]) == pytest.approx([1, -2, 3])
    with pytest.raises(ValueError, match='non-finite'):
        residual_stddev([float('nan'), 0, 0], [0, 0, 0])
