"""CARLA zero-origin georeference and GNSS residual helpers."""
import math

EARTH_RADIUS_M = 6378137.0


def zero_origin_geolocation(location):
    x, y, z = location
    return [math.degrees(2 * math.atan(math.exp(-y / EARTH_RADIUS_M))) - 90.,
            math.degrees(x / EARTH_RADIUS_M), z]


def residual_stddev(reading, expected, horizontal_stddev=0.000005, altitude_stddev=0.000005):
    if len(reading) != 3 or len(expected) != 3 or horizontal_stddev <= 0 or altitude_stddev <= 0:
        raise ValueError('invalid GNSS residual inputs')
    result = [(reading[i] - expected[i]) / (horizontal_stddev if i < 2 else altitude_stddev) for i in range(3)]
    if not all(math.isfinite(x) for x in result):
        raise ValueError('non-finite GNSS residual')
    return result
