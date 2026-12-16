"""Diagnostic Bench2Drive LiDAR specification and lossless point encoding."""
import io
import numpy as np

LIDAR_ID = 'LIDAR_TOP'
MAX_POINTS = 100000


def collector_lidar_spec():
    """The collection mount; the wrapper must also apply collector attributes."""
    return {'type': 'sensor.lidar.ray_cast', 'id': LIDAR_ID,
            'x': -.39, 'y': 0., 'z': 1.84, 'pitch': 0., 'roll': 0., 'yaw': 0.,
            'range': 85, 'rotation_frequency': 10, 'channels': 64, 'points_per_second': 600000,
            'upper_fov': 10, 'lower_fov': -30, 'atmosphere_attenuation_rate': .004,
            'dropoff_general_rate': 0., 'dropoff_intensity_limit': 0., 'dropoff_zero_intensity': 0.}


def collector_lidar_attributes(attributes):
    """Override leaderboard wrapper dropoff with the data collector settings."""
    result = dict(attributes)
    result.update(range='85', rotation_frequency='10', channels='64', upper_fov='10', lower_fov='-30',
                  points_per_second='600000', atmosphere_attenuation_rate='0.004',
                  dropoff_general_rate='0.0', dropoff_intensity_limit='0.0', dropoff_zero_intensity='0.0')
    return result


def validate_lidar_points(points):
    """Require bounded native float32 XYZ/intensity, with finite coordinates."""
    if (not isinstance(points, np.ndarray) or points.dtype != np.dtype('float32') or
            points.ndim != 2 or points.shape[1] != 4 or len(points) > MAX_POINTS or
            not np.isfinite(points).all()):
        raise ValueError('expected finite float32 LiDAR points with shape (N, 4) and bounded size')
    return points


def encode_lidar_points(points):
    points = validate_lidar_points(points)
    out = io.BytesIO()
    np.save(out, points, allow_pickle=False)
    return out.getvalue()


def decode_lidar_points(data):
    if not isinstance(data, bytes) or len(data) > MAX_POINTS * 16 + 1024:
        raise ValueError('invalid or oversized LiDAR payload')
    stream = io.BytesIO(data)
    points = np.load(stream, allow_pickle=False)
    if stream.tell() != len(data):
        raise ValueError('trailing LiDAR payload data')
    return validate_lidar_points(points)
