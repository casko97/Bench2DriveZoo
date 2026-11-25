import json

import cv2
import numpy as np
import pytest

from feedback_pipeline.contracts import Anchor, CollectionRun, EventWindow, Frame, TrainingRound, Trigger
from feedback_pipeline.multicamera_checkpoint_replay import load_multicamera_window
from feedback_pipeline.store import FeedbackStore

NAMES = ('CAM_FRONT', 'CAM_FRONT_LEFT')


def make_store(root, *, missing_left=None, unsync_left=None, short_history=False):
    store = FeedbackStore(root)
    ok, encoded = cv2.imencode('.png', np.zeros((360, 640, 3), dtype=np.uint8))
    assert ok
    image = store.put_artifact(encoded.tobytes(), 'image/png')
    checkpoint = store.put_artifact(json.dumps({'schema': 'test'}).encode(), 'application/json')
    records = [TrainingRound('round'), CollectionRun('run', round_id='round')]
    for number in range(12):
        artifacts = {name: image for name in NAMES if not (name == 'CAM_FRONT_LEFT' and number == missing_left)}
        sensor_frames = {name: number - (1 if name == 'CAM_FRONT_LEFT' and number == unsync_left else 0)
                         for name in NAMES}
        records.append(Frame('run:{}'.format(number), run_id='run', frame_number=number,
            metadata={'sensor_frames': sensor_frames},
            policy_context={'sampled_simulation': {'tick': number}, 'applied_control': {'brake': 1.0}},
            artifacts=artifacts))
    trigger = Trigger('trigger', run_id='run', frame_id='run:11')
    window = EventWindow('window', trigger_id='trigger', frame_ids=['run:{}'.format(n) for n in range(12)],
                         status='complete')
    history = ['run:{}'.format(n) for n in range(1 if short_history else 0, 10)]
    anchor = Anchor('anchor', trigger_id='trigger', frame_id='run:10', observation_history=history,
                    artifacts={'simulator_checkpoint': checkpoint})
    store.save(*(records + [trigger, window, anchor]))
    return store


def test_loads_two_cameras_and_ten_frames_of_precheckpoint_history(tmp_path):
    with make_store(tmp_path) as store:
        anchor, frames, recipe, images, samples, actions = load_multicamera_window(store, 'anchor', NAMES)
        assert anchor.id == 'anchor' and recipe == {'schema': 'test'}
        assert [f.frame_number for f in frames] == list(range(12))
        assert all(len(images[name]) == 12 for name in NAMES)
        assert samples[0] == {'tick': 0} and actions == [{'brake': 1.0}]


@pytest.mark.parametrize('options,message', [({'short_history': True}, 'insufficient'),
    ({'missing_left': 4}, 'artifact is missing'), ({'unsync_left': 5}, 'unsynchronized')])
def test_rejects_missing_history_or_second_camera_data(tmp_path, options, message):
    with make_store(tmp_path, **options) as store:
        with pytest.raises(ValueError, match=message):
            load_multicamera_window(store, 'anchor', NAMES)
