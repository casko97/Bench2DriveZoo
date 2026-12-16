import json
import cv2
import numpy as np
import pytest
from feedback_pipeline.replay_candidate_images import CAMERAS, ReplayCandidateImages


def test_captures_synchronized_copied_images(tmp_path):
    root = tmp_path / 'images'
    capture = ReplayCandidateImages(root, 100)
    arr = np.zeros((2, 3, 4), dtype=np.uint8)
    data = {name: (25, arr) for name in CAMERAS}
    assert not capture.capture(99, 25, data)
    assert capture.capture(100, 25, data)
    arr[:] = 255
    result = capture.close()
    assert result['source_frame'] == 100 and result['target_frame'] == 25
    assert set(result['cameras']) == set(CAMERAS)
    assert not cv2.imread(str(root / 'CAM_FRONT.png'), cv2.IMREAD_UNCHANGED).any()
    assert json.loads((root / 'manifest.json').read_text()) == result


def test_rejects_unsynchronized_and_missing_capture(tmp_path):
    capture = ReplayCandidateImages(tmp_path / 'images', 100)
    data = {name: (24, np.zeros((1, 1, 4), dtype=np.uint8)) for name in CAMERAS}
    with pytest.raises(ValueError, match='unsynchronized'):
        capture.capture(100, 25, data)
    with pytest.raises(RuntimeError, match='not reached'):
        capture.close()


def test_candidate_lidar_is_copied_and_synchronized(tmp_path):
    from feedback_pipeline.lidar_capture import decode_lidar_points
    capture = ReplayCandidateImages(tmp_path / 'images', 100)
    data = {name: (25, np.zeros((1, 1, 4), dtype=np.uint8)) for name in CAMERAS}
    points = np.array([[1., 2., 3., .5]], dtype=np.float32)
    data['LIDAR_TOP'] = (24, points)
    with pytest.raises(ValueError, match='LiDAR is unsynchronized'):
        capture.capture(100, 25, data)
    data['LIDAR_TOP'] = (25, points)
    capture.capture(100, 25, data)
    points[:] = 0
    result = capture.close()
    decoded = decode_lidar_points((capture.path / result['lidar']['file']).read_bytes())
    assert decoded.tolist() == [[1., 2., 3., .5]]
