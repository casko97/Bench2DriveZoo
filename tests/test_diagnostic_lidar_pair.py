import hashlib

import numpy as np
import pytest

from feedback_pipeline.diagnostic_lidar_pair import verify_lidar_pair
from feedback_pipeline.lidar_capture import encode_lidar_points


def sha(data):
    return hashlib.sha256(data).hexdigest()


def test_pair_requires_matching_artifacts_and_trace(tmp_path):
    points = np.array([[1., 2., 3., .5]], dtype=np.float32)
    data = encode_lidar_points(points)
    digest, raw = sha(data), sha(points.tobytes())
    (tmp_path / 'blobs').mkdir()
    (tmp_path / 'blobs' / digest).write_bytes(data)
    capture = tmp_path / 'capture'
    capture.mkdir()
    (capture / '00000012_LIDAR_TOP.npy').write_bytes(data)
    ref = {'digest': digest, 'size': len(data)}
    item = {'file': '00000012_LIDAR_TOP.npy', 'sensor_frame': 21, 'npy_sha256': digest,
            'raw_sha256': raw, 'shape': [1, 4], 'dtype': 'float32'}
    source_obs = {'frame': 12, 'sha256': raw, 'shape': [1, 4], 'dtype': 'float32'}
    target_obs = dict(source_obs, frame=21)
    original, target = verify_lidar_pair(tmp_path, capture, 12, 21, ref, item, source_obs, target_obs)
    assert original['points'] == target['points'] == 1
    with pytest.raises(ValueError, match='trace'):
        verify_lidar_pair(tmp_path, capture, 12, 21, ref, item, source_obs, dict(target_obs, frame=22))
    (capture / item['file']).write_bytes(data + b'altered')
    with pytest.raises(ValueError, match='integrity'):
        verify_lidar_pair(tmp_path, capture, 12, 21, ref, item, source_obs, target_obs)
