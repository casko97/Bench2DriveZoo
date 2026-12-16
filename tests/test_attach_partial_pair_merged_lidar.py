import hashlib

import numpy as np
import pytest

from feedback_pipeline.lidar_capture import encode_lidar_points
from scripts.attach_partial_pair_merged_lidar import attach


def test_attach_checks_alignment_and_file_integrity(tmp_path):
    data = encode_lidar_points(np.array([[1., 2., 3., .5]], dtype=np.float32))
    (tmp_path / 'cloud.npy').write_bytes(data)
    digest = hashlib.sha256(data).hexdigest()
    pair = {'schema': 'feedback-partial-reconstruction-pair-v1', 'training_ready': False,
            'limitations': ['LiDAR half-sweeps are not yet merged'], 'samples': []}
    report = {'schema': 'feedback-partial-pair-merged-lidar-v1', 'training_ready': False,
              'pair_sha256': 'x', 'coordinate_system': 'ego', 'samples': []}
    for frame in range(41):
        pair['samples'].append({'original_source_frame': frame, 'target_frame': frame+100,
                                'relative_time_seconds': frame*.1, 'original': {}, 'reconstructed': {}})
        report['samples'].append({'original_source_frame': frame, 'target_frame': frame+100,
                                  'relative_time_seconds': frame*.1,
                                  'branches': {name: {'file': 'cloud.npy', 'sha256': digest, 'points': 1}
                                               for name in ('original', 'reconstructed')}})
    result = attach(pair, 'x', report, tmp_path)
    assert result['samples'][0]['original']['merged_lidar']['points'] == 1
    assert 'merged_lidar' not in pair['samples'][0]['original']
    report['samples'][0]['branches']['original']['sha256'] = 'bad'
    with pytest.raises(ValueError, match='artifact mismatch'):
        attach(pair, 'x', report, tmp_path)
