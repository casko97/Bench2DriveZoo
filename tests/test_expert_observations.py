import json
import numpy as np
import pytest

from feedback_pipeline.expert_observations import save_expert_observations
from feedback_pipeline.store import FeedbackStore


def test_saves_lossless_synchronized_observations(tmp_path):
    cv2 = pytest.importorskip('cv2')
    camera = [np.full((2, 3, 3), value, dtype=np.uint8) for value in (10, 20)]
    rows = [{'offset': i, 'source_frame': 50 + i, 'replay_frame': 100 + i,
             'simulation_time_seconds': 2.0 + i * .05, 'navigation': {'GPS': [0., 0., 0.], 'IMU': [float(i)] * 7, 'SPEED': [0.]},
             'state': {'speed': i}, 'control_applied': None if not i else {'throttle': .5}}
            for i in range(2)]
    with FeedbackStore(tmp_path) as store:
        artifacts, manifest = save_expert_observations(store, {'CAM_FRONT': camera}, rows)
        assert not manifest['training_ready']
        assert json.loads(store.read_artifact(artifacts['observation_manifest'])) == manifest
        for index, row in enumerate(manifest['frames']):
            image = cv2.imdecode(np.frombuffer(store.read_artifact(artifacts[row['camera_artifacts']['CAM_FRONT']]),
                                              dtype=np.uint8), cv2.IMREAD_COLOR)
            np.testing.assert_array_equal(image, camera[index])
        assert manifest['frames'][1]['control_applied'] == {'throttle': .5}


def test_rejects_missing_or_misaligned_observations(tmp_path):
    pytest.importorskip('cv2')
    images = {'CAM_FRONT': [np.zeros((2, 2, 3), dtype=np.uint8)] * 2}
    rows = [{'offset': i, 'source_frame': i, 'replay_frame': 5 + 2*i,
             'simulation_time_seconds': float(i), 'state': {},
             'navigation': {'GPS': [0.] * 3, 'IMU': [0.] * 7, 'SPEED': [0.]},
             'control_applied': None if i == 0 else {}} for i in range(2)]
    with FeedbackStore(tmp_path) as store:
        with pytest.raises(ValueError, match='consecutive'):
            save_expert_observations(store, images, rows)
        with pytest.raises(ValueError, match='lengths'):
            save_expert_observations(store, images, rows[:1])


def test_streaming_writer_limits_frames_and_does_not_retain_images(tmp_path):
    pytest.importorskip('cv2')
    import weakref
    from feedback_pipeline.expert_observations import ExpertObservationWriter
    row = {'offset': 0, 'source_frame': 8, 'replay_frame': 20, 'simulation_time_seconds': 0.4,
           'state': {}, 'navigation': {'GPS': [0.] * 3, 'IMU': [0.] * 7, 'SPEED': [0.]},
           'control_applied': None}
    with FeedbackStore(tmp_path) as store:
        writer = ExpertObservationWriter(store, ['CAM_FRONT'], 1)
        image = np.zeros((2, 3, 3), dtype=np.uint8)
        ref = weakref.ref(image)
        writer.append(row, {'CAM_FRONT': image})
        del image
        assert ref() is None
        with pytest.raises(ValueError, match='frame limit'):
            writer.append(row, {'CAM_FRONT': np.zeros((2, 3, 3), dtype=np.uint8)})
        _, manifest = writer.finish()
        assert len(manifest['frames']) == 1
        with pytest.raises(ValueError, match='finished'):
            writer.finish()
