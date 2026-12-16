import hashlib
import json
from pathlib import Path
import subprocess
import sys
import cv2
import numpy as np
import pytest
from feedback_pipeline.diagnostic_multicamera_capture import (DiagnosticMulticameraCapture,
    diagnostic_capture_start, diagnostic_frame_markers, diagnostic_sample_rows)


def test_extra_lidar_sweep_preserves_boundary_aligned_samples():
    assert diagnostic_capture_start(0, 100, True) == 79
    assert diagnostic_capture_start(0, 100, False) == 80
    assert diagnostic_capture_start(80, 100, True) == 80
    rows = [{'source_frame': frame} for frame in range(79, 161)]
    selected = diagnostic_sample_rows(rows, 100)
    assert [r['source_frame'] for r in selected] == list(range(80, 161, 2))


def test_replay_marker_can_verify_extra_sweep_without_video_frame():
    records = [{'kind': 'replayed_control', 'frame': 10, 'source_frame': 79},
               {'kind': 'replayed_control', 'frame': 11, 'source_frame': 80},
               {'kind': 'diagnostic_pdm_video_frame', 'frame': 11, 'source_frame': 80,
                'policy': 'recorded_source_control'}]
    markers = diagnostic_frame_markers(records, 100)
    assert markers[10]['source_frame'] == 79 and markers[10]['policy'] == 'recorded_source_control'
    records[-1]['source_frame'] = 81
    with pytest.raises(ValueError, match='disagree'):
        diagnostic_frame_markers(records, 100)
from feedback_pipeline.replay_candidate_images import CAMERAS


def input_frame(frame):
    image = np.full((3, 4, 4), frame % 255, dtype=np.uint8)
    return {**{name: (frame, image) for name in CAMERAS},
            'GPS': (frame, np.array([1., 2., 3.])), 'IMU': (frame, np.zeros(7)),
            'SPEED': (frame, {'speed': 1.})}


def test_saves_synchronized_lossless_cameras_and_frame_metadata(tmp_path):
    capture = DiagnosticMulticameraCapture(tmp_path / 'capture', 10, 12, 11, queue_frames=1)
    for source in range(10, 13):
        target = source + 90
        assert capture.capture(source, target, target * .05, input_frame(target), {'steer': .2}, {})
    result = capture.close()
    assert result['status'] == 'complete' and result['training_ready'] is False
    rows = [json.loads(line) for line in (capture.path / 'frames.jsonl').read_text().splitlines()]
    assert [row['policy'] for row in rows] == ['recorded_source_control', 'pdm', 'pdm']
    assert [row['target_frame'] for row in rows] == [100, 101, 102]
    for row in rows:
        for item in row['cameras'].values():
            data = (capture.path / item['file']).read_bytes()
            image = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_UNCHANGED)
            assert hashlib.sha256(data).hexdigest() == item['png_sha256']
            assert hashlib.sha256(image.tobytes()).hexdigest() == item['raw_sha256']


def test_mismatched_sensor_or_incomplete_capture_is_rejected(tmp_path):
    capture = DiagnosticMulticameraCapture(tmp_path / 'capture', 10, 11, 11)
    bad = input_frame(100)
    bad['CAM_FRONT'] = (99, bad['CAM_FRONT'][1])
    with pytest.raises(ValueError, match='camera frame mismatch'):
        capture.capture(10, 100, 5., bad, {}, {})
    assert capture.capture(10, 100, 5., input_frame(100), {}, {})
    with pytest.raises(RuntimeError, match='incomplete'):
        capture.close()
    assert not (capture.path / 'summary.json').exists()


def test_optional_lidar_is_synchronized_and_preserved(tmp_path):
    from feedback_pipeline.lidar_capture import decode_lidar_points
    capture = DiagnosticMulticameraCapture(tmp_path / 'capture', 10, 10, 10, include_lidar=True)
    inputs = input_frame(100)
    points = np.array([[1., 2., 3., .5]], dtype=np.float32)
    inputs['LIDAR_TOP'] = (99, points)
    with pytest.raises(ValueError, match='LiDAR frame mismatch'):
        capture.capture(10, 100, 5., inputs, {}, {})
    inputs['LIDAR_TOP'] = (100, points)
    capture.capture(10, 100, 5., inputs, {}, {})
    assert capture.close()['includes_lidar'] is True
    row = json.loads((capture.path / 'frames.jsonl').read_text())
    saved = decode_lidar_points((capture.path / row['lidar']['file']).read_bytes())
    assert saved.tobytes() == points.tobytes()


def test_audit_rejects_tampered_image(tmp_path):
    capture = DiagnosticMulticameraCapture(tmp_path / 'capture', 10, 10, 10)
    inputs = input_frame(100)
    capture.capture(10, 100, 5., inputs, {'steer': .2}, {
        name: {'sensor_frame': 100, 'snapshot_frame': 100, 'status': 'unavailable'} for name in CAMERAS})
    capture.close()
    row = json.loads((capture.path / 'frames.jsonl').read_text())
    sensors = {name: {'frame': 100, 'sha256': item['raw_sha256'], 'shape': item['shape'], 'dtype': item['dtype']}
               for name, item in row['cameras'].items()}
    sensors.update(row['navigation'])
    records = [{'kind': 'run_settings'}, {'kind': 'frame', 'frame': 100, 'offset': 0},
               {'kind': 'observation', 'frame': 100, 'elapsed_seconds': 5., 'sensors': sensors},
               {'kind': 'submitted_control', 'frame': 100, 'submitted_command': {'steer': .2}},
               {'kind': 'diagnostic_pdm_video_frame', 'frame': 100, 'source_frame': 10, 'policy': 'pdm'},
               {'kind': 'trace_complete', 'dropped': 0}]
    trace = tmp_path / 'trace.jsonl'
    trace.write_text(''.join(json.dumps(dict(record, sequence=i)) + '\n' for i, record in enumerate(records)))
    script = Path(__file__).resolve().parents[1] / 'scripts/audit_diagnostic_multicamera.py'
    args = [sys.executable, str(script), '--capture', str(capture.path), '--trace', str(trace),
            '--output', str(tmp_path / 'audit.json')]
    subprocess.run(args, check=True, capture_output=True)
    image_path = capture.path / row['cameras']['CAM_FRONT']['file']
    image_path.write_bytes(image_path.read_bytes() + b'tamper')
    bad = subprocess.run(args[:-1] + [str(tmp_path / 'bad.json')], capture_output=True, text=True)
    assert bad.returncode != 0 and 'file digest differs' in bad.stderr
