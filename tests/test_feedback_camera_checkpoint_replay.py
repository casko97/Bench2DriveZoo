import json

import cv2
import numpy as np
import pytest

from feedback_pipeline.camera_checkpoint_replay import load_camera_window
from feedback_pipeline.contracts import Anchor, CollectionRun, EventWindow, Frame, TrainingRound, Trigger
from feedback_pipeline.store import FeedbackStore


def make_store(root, *, numbers=(10, 11), bad_sensor=False, missing_image=False):
    store = FeedbackStore(root)
    ok, encoded = cv2.imencode('.png', np.zeros((360, 640, 3), dtype=np.uint8))
    assert ok
    image = store.put_artifact(encoded.tobytes(), 'image/png')
    checkpoint = store.put_artifact(json.dumps({'schema': 'test'}).encode(), 'application/json')
    records = [TrainingRound('round'), CollectionRun('run', round_id='round')]
    for index, number in enumerate(numbers):
        records.append(Frame('run:{}'.format(number), run_id='run', frame_number=number,
            metadata={'sensor_frames': {'CAM_FRONT': number - (1 if bad_sensor and index else 0)}},
            policy_context={'sampled_simulation': {'tick': number}, 'applied_control': {'brake': 1.0}},
            artifacts={} if missing_image and index else {'CAM_FRONT': image}))
    trigger = Trigger('trigger', run_id='run', frame_id='run:{}'.format(numbers[-1]))
    window = EventWindow('window', trigger_id='trigger', frame_ids=['run:{}'.format(n) for n in numbers],
                         status='complete')
    anchor = Anchor('anchor', trigger_id='trigger', frame_id='run:{}'.format(numbers[0]),
                    artifacts={'simulator_checkpoint': checkpoint})
    store.save(*(records + [trigger, window, anchor]))
    return store


def test_loads_aligned_images_controls_and_checkpoint(tmp_path):
    with make_store(tmp_path) as store:
        anchor, frames, recipe, images, samples, actions = load_camera_window(store, 'anchor')
        assert anchor.id == 'anchor'
        assert [frame.frame_number for frame in frames] == [10, 11]
        assert recipe == {'schema': 'test'}
        assert len(images) == 2 and images[0].shape == (360, 640, 3)
        assert samples == [{'tick': 10}, {'tick': 11}]
        assert actions == [{'brake': 1.0}]


@pytest.mark.parametrize('options,message', [({'numbers': (10, 12)}, 'contiguous'),
                                               ({'bad_sensor': True}, 'unsynchronized'),
                                               ({'missing_image': True}, 'artifact is missing')])
def test_rejects_incomplete_or_unsynchronized_window(tmp_path, options, message):
    with make_store(tmp_path, **options) as store:
        with pytest.raises(ValueError, match=message):
            load_camera_window(store, 'anchor')
