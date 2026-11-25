import math

import numpy as np
import pytest

from feedback_pipeline.vad_observation_replay import route_node


def test_recorded_local_target_is_recovered_from_route_node():
    position = np.array([128.2, -41.7])
    target = np.array([2.8, 8.1])
    compass = 1.37
    node = route_node(position, compass, target)
    delta = np.array([node[0] - position[0], -node[1] + position[1]])
    rotation = np.array([[math.cos(compass), -math.sin(compass)],
                         [math.sin(compass), math.cos(compass)]])
    assert rotation @ delta == pytest.approx(target, abs=1e-12)


def test_route_node_rejects_invalid_compass():
    with pytest.raises(ValueError):
        route_node([0, 0], float('nan'), [1, 2])


def test_read_window_checks_alignment_and_artifact_integrity(tmp_path):
    import cv2
    from feedback_pipeline.contracts import CollectionRun, EventWindow, Frame, TrainingRound, Trigger
    from feedback_pipeline.store import FeedbackStore
    from feedback_pipeline.vad_observation_replay import CAMERAS, read_image, read_window

    with FeedbackStore(tmp_path) as store:
        ok, encoded = cv2.imencode('.png', np.zeros((900, 1600, 4), dtype=np.uint8))
        assert ok
        artifact = store.put_artifact(encoded.tobytes(), 'image/png')
        records = [TrainingRound('round'), CollectionRun('run', round_id='round')]
        for number in (1, 2):
            nav = {name: {'frame': number, 'value': []} for name in ('GPS', 'IMU', 'SPEED')}
            context = {'sensor_values': nav, 'previous_controls': [],
                       'planned_trajectories': {'command': 0, 'target': [0., 0.], 'all_plan': [0] * 6}}
            records.append(Frame('run:{}'.format(number), run_id='run', frame_number=number,
                policy_context=context, metadata={'sensor_frames': {name: number for name in CAMERAS}},
                artifacts={name: artifact for name in CAMERAS}))
        trigger = Trigger('trigger', run_id='run', frame_id='run:2')
        window = EventWindow('window', trigger_id='trigger', frame_ids=['run:1', 'run:2'], status='complete')
        store.save(*(records + [trigger, window]))
    result = read_window(tmp_path, 'window')
    assert len(result['frames']) == 2
    artifact_data = result['frames'][0]['artifacts']['CAM_FRONT']
    assert read_image(tmp_path, artifact_data).shape == (900, 1600, 4)
    (tmp_path / 'blobs' / artifact_data['digest']).write_bytes(b'corrupt')
    with pytest.raises(ValueError, match='integrity'):
        read_image(tmp_path, artifact_data)
