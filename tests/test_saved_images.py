import hashlib
import json

import numpy as np
import pytest

cv2 = pytest.importorskip('cv2')
from feedback_pipeline.contracts import CollectionRun, TrainingRound
from feedback_pipeline.diagnostic_multicamera_capture import DiagnosticMulticameraCapture
from feedback_pipeline.replay_candidate_images import CAMERAS
from feedback_pipeline.saved_images import captured, decode, encode, jpeg_requested
from feedback_pipeline.window_recorder import AsyncWindowRecorder, CapturedFrame
from scripts.export_openloop_pair import save_image

IMAGE = np.random.RandomState(0).randint(0, 255, (90, 160, 4), dtype=np.uint8)
DIGEST = hashlib.sha256(IMAGE.tobytes()).hexdigest()


def test_exported_clip_is_the_same_file_whether_recorded_as_jpeg_or_png(tmp_path):
    for jpeg in (True, False):
        (tmp_path / 'source').write_bytes(encode(IMAGE, jpeg))
        save_image(tmp_path / 'source', tmp_path / str(jpeg) / 'a.jpg')
    assert (tmp_path / 'True/a.jpg').read_bytes() == (tmp_path / 'False/a.jpg').read_bytes()


def test_digest_is_that_of_the_original_pixels():
    image, digest = decode(encode(IMAGE, False))
    assert digest == DIGEST and np.array_equal(image, IMAGE)
    image, digest = decode(encode(IMAGE, True), DIGEST)
    assert digest == DIGEST and image.shape == IMAGE.shape
    with pytest.raises(ValueError, match='without the digest'):
        decode(encode(IMAGE, True))


def test_jpeg_is_the_default_and_bad_settings_are_refused():
    assert jpeg_requested({}) and not jpeg_requested({'FEEDBACK_LOSSLESS_IMAGES': '1'})
    with pytest.raises(ValueError):
        jpeg_requested({'FEEDBACK_LOSSLESS_IMAGES': 'yes'})


def test_recorder_keeps_original_digests_of_jpeg_frames(tmp_path):
    recorder = AsyncWindowRecorder(tmp_path, TrainingRound('r'), CollectionRun('run', round_id='r'), jpeg=True)
    encoded = recorder._encode(CapturedFrame(1, .05, {}, [], [], {}, {'CAM_FRONT': (1, IMAGE)}), True)
    recorder.close()
    assert encoded.raw_sha256 == {'CAM_FRONT': DIGEST} and encoded.sensors['CAM_FRONT'][1][:2] == b'\xff\xd8'


def test_captured_jpeg_is_checked(tmp_path):
    capture = DiagnosticMulticameraCapture(tmp_path / 'capture', 10, 10, 10, jpeg=True)
    inputs = {**{name: (100, IMAGE) for name in CAMERAS}, 'GPS': (100, np.zeros(3)), 'IMU': (100, np.zeros(7)),
              'SPEED': (100, {'speed': 1.})}
    capture.capture(10, 100, 5., inputs, {}, {})
    capture.close()
    item = json.loads((capture.path / 'frames.jsonl').read_text())['cameras']['CAM_FRONT']
    image, record = captured(capture.path, item, '00000010_CAM_FRONT')
    assert image.shape == IMAGE.shape and item['raw_sha256'] == DIGEST and record['encoding'] == 'jpeg'
    path = capture.path / item['file']
    path.write_bytes(path.read_bytes() + b'x')
    with pytest.raises(ValueError, match='digest'):
        captured(capture.path, item, '00000010_CAM_FRONT')
