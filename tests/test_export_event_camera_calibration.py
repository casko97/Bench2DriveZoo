import json
from pathlib import Path
import subprocess
import sys

from feedback_pipeline.contracts import Anchor, CollectionRun, Frame, TrainingRound, Trigger
from feedback_pipeline.store import FeedbackStore

CAMERAS = ('CAM_FRONT', 'CAM_FRONT_LEFT', 'CAM_FRONT_RIGHT', 'CAM_BACK', 'CAM_BACK_LEFT', 'CAM_BACK_RIGHT')


def make_store(path, pose_frame):
    specs = [{'id': name, 'type': 'sensor.camera.rgb', 'width': 1600, 'height': 900, 'fov': 70,
              'x': .8, 'y': 0., 'z': 1.6, 'pitch': 0., 'roll': 0., 'yaw': 0.} for name in CAMERAS]
    pose = {'status': 'observed_snapshot', 'sensor_frame': pose_frame, 'snapshot_frame': pose_frame,
            'actor_id': 9, 'location': {'x': .8, 'y': 0., 'z': 1.6},
            'rotation_degrees': {'pitch': 0., 'yaw': 0., 'roll': 0.}}
    with FeedbackStore(path) as store:
        artifact = store.put_artifact(b'camera bytes', 'image/png')
        store.save(TrainingRound('round', configuration={'sensors': specs}),
                   CollectionRun('run', round_id='round'),
                   Frame('frame', run_id='run', frame_number=4, simulation_time_seconds=.2,
                         ego_state={'location': {'x': 0., 'y': 0., 'z': 0.},
                                    'rotation_degrees': {'pitch': 0., 'yaw': 0., 'roll': 0.}},
                         policy_context={'camera_pose_observations': {'CAM_FRONT': pose}},
                         artifacts={name: artifact for name in CAMERAS}),
                   Trigger('trigger', run_id='run', frame_id='frame'),
                   Anchor('anchor', trigger_id='trigger', frame_id='frame'))


def test_export_labels_snapshot_and_rejects_mismatched_frames(tmp_path):
    script = Path(__file__).resolve().parents[1] / 'scripts/export_event_camera_calibration.py'
    store = tmp_path / 'good'
    make_store(store, 4)
    output = tmp_path / 'camera.json'
    args = [sys.executable, str(script), '--feedback-data', str(store), '--anchor', 'anchor', '--output', str(output)]
    subprocess.run(args, check=True, capture_output=True)
    report = json.loads(output.read_text())
    assert report['training_ready'] is False
    assert report['cameras']['CAM_FRONT']['camera_pose_status'] == 'observed_snapshot'
    assert 'snapshot_world2cam' in report['cameras']['CAM_FRONT']
    assert report['cameras']['CAM_BACK']['camera_pose_status'] == 'unavailable'
    bad = tmp_path / 'bad'
    make_store(bad, 3)
    result = subprocess.run([sys.executable, str(script), '--feedback-data', str(bad), '--anchor', 'anchor',
                             '--output', str(tmp_path / 'bad.json')], capture_output=True, text=True)
    assert result.returncode != 0 and 'snapshot and image frame differ' in result.stderr
