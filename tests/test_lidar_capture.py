import numpy as np
import pytest
from feedback_pipeline.lidar_capture import (collector_lidar_attributes, collector_lidar_spec,
                                              decode_lidar_points, encode_lidar_points)


def test_roundtrip_preserves_every_float_and_empty_sweep():
    for points in (np.array([[1.25, -2.5, 0., .7], [5., 6., 7., .2]], dtype=np.float32),
                   np.empty((0, 4), dtype=np.float32)):
        result = decode_lidar_points(encode_lidar_points(points))
        assert result.dtype == points.dtype and result.shape == points.shape
        assert result.tobytes() == points.tobytes()


def test_rejects_bad_shapes_nonfinite_and_trailing_bytes():
    with pytest.raises(ValueError):
        encode_lidar_points(np.ones((2, 3), dtype=np.float32))
    with pytest.raises(ValueError):
        encode_lidar_points(np.array([[0., 0., float('nan'), 1.]], dtype=np.float32))
    with pytest.raises(ValueError):
        decode_lidar_points(encode_lidar_points(np.zeros((1, 4), dtype=np.float32)) + b'x')


def test_spec_and_attributes_match_data_collector():
    spec = collector_lidar_spec()
    assert (spec['id'], spec['x'], spec['z']) == ('LIDAR_TOP', -.39, 1.84)
    attrs = collector_lidar_attributes({'dropoff_general_rate': '.45', 'role_name': 'LIDAR_TOP'})
    assert attrs['dropoff_general_rate'] == '0.0' and attrs['points_per_second'] == '600000'
    assert attrs['rotation_frequency'] == '10' and attrs['role_name'] == 'LIDAR_TOP'
