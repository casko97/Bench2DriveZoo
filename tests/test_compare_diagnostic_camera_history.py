import hashlib
import json
from pathlib import Path
import subprocess
import sys

import cv2
import numpy as np
from feedback_pipeline.contracts import Anchor, CollectionRun, EventWindow, Frame, TrainingRound, Trigger
from feedback_pipeline.diagnostic_multicamera_capture import DiagnosticMulticameraCapture
from feedback_pipeline.replay_candidate_images import CAMERAS
from feedback_pipeline.store import FeedbackStore


def write_trace(path, rows):
    path.write_text(''.join(json.dumps(dict(row, sequence=index)) + '\n' for index, row in enumerate(rows)))


def test_history_audit_verifies_images_and_excludes_pdm_frames(tmp_path):
    image = np.full((3, 4, 4), 20, np.uint8)
    ok, encoded = cv2.imencode('.png', image)
    assert ok
    store_path = tmp_path / 'feedback'
    with FeedbackStore(store_path) as store:
        artifact = store.put_artifact(encoded.tobytes(), 'image/png')
        store.save(TrainingRound('round'), CollectionRun('run', round_id='round'),
                   Frame('frame10', run_id='run', frame_number=10, artifacts={name: artifact for name in CAMERAS}),
                   Frame('frame11', run_id='run', frame_number=11, artifacts={name: artifact for name in CAMERAS}),
                   Trigger('trigger', run_id='run', frame_id='frame11'),
                   EventWindow('window', trigger_id='trigger', frame_ids=['frame10', 'frame11']),
                   Anchor('anchor', trigger_id='trigger', frame_id='frame11'))
    capture = DiagnosticMulticameraCapture(tmp_path / 'capture', 10, 11, 11)
    for source in (10, 11):
        target = source + 90
        data = {**{name: (target, np.full((3, 4, 4), target, np.uint8)) for name in CAMERAS},
                'GPS': (target, np.zeros(3)), 'IMU': (target, np.zeros(7)), 'SPEED': (target, {'speed': 1.})}
        capture.capture(source, target, target * .05, data, {}, {})
    capture.close()
    rows = [json.loads(line) for line in (capture.path / 'frames.jsonl').read_text().splitlines()]
    actor = {'id': 1, 'type': 'vehicle.test', 'role': 'hero',
             'transform': {'location': [0, 0, 0], 'rotation': [0, 0, 0]},
             'velocity': [0, 0, 0], 'angular_velocity': [0, 0, 0], 'acceleration': [0, 0, 0]}
    def frame(number):
        return {'kind': 'frame', 'frame': number, 'offset': 0, 'actors': [actor], 'traffic_lights': [], 'weather': {}}
    source = tmp_path / 'source.jsonl'
    source_sensors = {name: {'sha256': hashlib.sha256(image.tobytes()).hexdigest()} for name in CAMERAS}
    write_trace(source, [{'kind': 'run_settings'}, frame(10),
                         {'kind': 'observation', 'frame': 10, 'sensors': source_sensors},
                         {'kind': 'trace_complete', 'dropped': 0}])
    digest = hashlib.sha256(source.read_bytes()).hexdigest()
    target = tmp_path / 'target.jsonl'
    target_sensors = {name: {'sha256': item['raw_sha256']} for name, item in rows[0]['cameras'].items()}
    write_trace(target, [{'kind': 'run_settings', 'control_replay_source_sha256': digest}, frame(100),
                         {'kind': 'observation', 'frame': 100, 'sensors': target_sensors},
                         {'kind': 'replayed_control', 'frame': 100, 'source_frame': 10},
                         {'kind': 'trace_complete', 'dropped': 0}])
    bundle = tmp_path / 'bundle.json'
    bundle.write_text(json.dumps({'schema': 'feedback-benchmark-event-source-v1', 'trace_sha256': digest,
                                  'candidate_frame': 11, 'window_id': 'window'}))
    script = Path(__file__).resolve().parents[1] / 'scripts/compare_diagnostic_camera_history.py'
    output = tmp_path / 'report.json'
    args = [sys.executable, str(script), '--source-bundle', str(bundle), '--source-trace', str(source),
            '--feedback-data', str(store_path), '--target-trace', str(target), '--capture', str(capture.path),
            '--output', str(output)]
    subprocess.run(args, check=True, capture_output=True)
    result = json.loads(output.read_text())
    assert result['frames'] == 1 and result['training_ready'] is False
    assert result['camera_observations']['CAM_FRONT'][0]['mean_absolute_bgr'] == 80.
    assert result['same_id_actor_observations']['max_absolute_errors']['position_m'] == 0.
    wrong_boundary = subprocess.run(args + ['--diagnostic-boundary-source-frame', '12'], capture_output=True, text=True)
    assert wrong_boundary.returncode != 0 and 'different boundary' in wrong_boundary.stderr
    no_handoff = subprocess.run(args + ['--include-boundary'], capture_output=True, text=True)
    assert no_handoff.returncode != 0 and 'boundary missing or ambiguous' in no_handoff.stderr
    image_path = capture.path / rows[0]['cameras']['CAM_FRONT']['file']
    image_path.write_bytes(image_path.read_bytes() + b'corrupt')
    bad = subprocess.run(args[:-1] + [str(tmp_path / 'bad.json')], capture_output=True, text=True)
    assert bad.returncode != 0 and 'PNG digest mismatch' in bad.stderr
