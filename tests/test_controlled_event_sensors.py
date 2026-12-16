from types import SimpleNamespace
import threading

import numpy as np
import pytest

from feedback_pipeline.benchmark_common_start import CAMERAS
from feedback_pipeline.controlled_event_sensors import ControlledEventSensors


def measurement(frame, raw, camera=True):
    transform = SimpleNamespace(location=SimpleNamespace(x=1., y=2., z=3.),
                                rotation=SimpleNamespace(pitch=0., yaw=0., roll=0.))
    return SimpleNamespace(frame=frame, timestamp=frame * .05, raw_data=raw, transform=transform,
                           width=1, height=1)


def test_capture_records_aligned_full_interval(tmp_path):
    recorder = ControlledEventSensors(tmp_path / 'event', 100, 200, 300, [{'id': name} for name in CAMERAS])
    try:
        lidar = np.array([[1., 2., 3., .5]], dtype=np.float32).tobytes()
        for frame in range(79, 161):
            recorder._capture('LIDAR_TOP', measurement(frame, lidar, False))
            if frame % 2 == 0:
                for name in CAMERAS:
                    recorder.camera_callback(name, measurement(frame, bytes((1, 2, 3, 255))))
            recorder.wait_capacity()
        manifest = recorder.finish()
        assert len(manifest['frames']) == 82
        assert sum('cameras' in row for row in manifest['frames']) == 41
        assert manifest['frames'][21]['original_source_frame'] == 300
        assert (recorder.path / manifest['frames'][21]['cameras']['CAM_FRONT']['file']).is_file()
        assert manifest['camera_timestamp_check']['status'] == 'matched'
        assert not manifest['training_ready']
    finally:
        recorder.close()


def test_post_only_capture_requires_only_future_frames(tmp_path):
    recorder = ControlledEventSensors(tmp_path / 'event', 100, 200, 300,
                                      [{'id': name} for name in CAMERAS], post_only=True)
    try:
        lidar = np.array([[1., 2., 3., .5]], dtype=np.float32).tobytes()
        for frame in range(101, 162):
            recorder._capture('LIDAR_TOP', measurement(frame, lidar, False))
            if frame % 2 == 0:
                for name in CAMERAS:
                    recorder.camera_callback(name, measurement(frame, bytes((1, 2, 3, 255))))
            recorder.wait_capacity()
        manifest = recorder.finish()
        assert manifest['post_only'] is True
        assert len(manifest['frames']) == 61
        assert sum('cameras' in row for row in manifest['frames']) == 30
        assert manifest['frames'][0]['original_source_frame'] == 301
        assert manifest['frames'][-1]['original_source_frame'] == 361
        assert manifest['training_ready'] is False
    finally:
        recorder.close()


def test_missing_frames_do_not_complete(tmp_path):
    recorder = ControlledEventSensors(tmp_path / 'event', 100, 200, 300, [{'id': name} for name in CAMERAS])
    try:
        with pytest.raises(TimeoutError, match='frames missing'):
            recorder.finish(timeout=.01)
    finally:
        recorder.close()


def test_unsupported_lidar_phase_delay_is_rejected(tmp_path):
    with pytest.raises(ValueError, match='phase delay'):
        ControlledEventSensors(tmp_path / 'event', 100, 200, 300,
                               [{'id': name} for name in CAMERAS], lidar_phase_delay_ticks=2)


def test_camera_only_recording_is_explicitly_missing_lidar(tmp_path):
    recorder = ControlledEventSensors(tmp_path / 'event', 100, 200, 300,
                                      [{'id': name} for name in CAMERAS], include_lidar=False)
    try:
        for frame in range(80, 161, 2):
            for name in CAMERAS:
                recorder.camera_callback(name, measurement(frame, bytes((1, 2, 3, 255))))
            recorder.wait_capacity()
        manifest = recorder.finish()
        assert len(manifest['frames']) == 41
        assert manifest['lidar_spec'] is None
        assert all('lidar' not in row for row in manifest['frames'])
        assert manifest['camera_timestamp_check']['status'] == 'unavailable'
        assert not manifest['training_ready']
    finally:
        recorder.close()


def test_camera_timestamp_mismatch_is_not_hidden_by_equal_frame_numbers(tmp_path):
    recorder = ControlledEventSensors(tmp_path / 'event', 100, 200, 300, [{'id': name} for name in CAMERAS])
    try:
        lidar = np.zeros((1, 4), dtype=np.float32).tobytes()
        for frame in range(79, 161):
            recorder._capture('LIDAR_TOP', measurement(frame, lidar, False))
            if frame % 2 == 0:
                for name in CAMERAS:
                    camera = measurement(frame, bytes((1, 2, 3, 255)))
                    if name == 'CAM_FRONT_LEFT' and frame == 100:
                        camera.timestamp += .05
                    recorder.camera_callback(name, camera)
            recorder.wait_capacity()
        check = recorder.finish()['camera_timestamp_check']
        assert check['status'] == 'mismatch'
        assert len(check['mismatches']) == 1
        assert check['mismatches'][0]['camera'] == 'CAM_FRONT_LEFT'
        assert check['mismatches'][0]['timestamp_difference_seconds'] == pytest.approx(.05)
    finally:
        recorder.close()


def test_full_writer_queue_fails_without_blocking_sensor_callback(tmp_path, monkeypatch):
    gate = threading.Event()
    writer = ControlledEventSensors._writer
    def gated_writer(self):
        gate.wait(5.)
        writer(self)
    monkeypatch.setattr(ControlledEventSensors, '_writer', gated_writer)
    recorder = ControlledEventSensors(tmp_path / 'event', 100, 200, 300, [{'id': name} for name in CAMERAS])
    try:
        for frame in range(79, 144):
            recorder._capture('LIDAR_TOP', measurement(frame, np.zeros((1, 4), dtype=np.float32).tobytes(), False))
        with pytest.raises(RuntimeError, match='capture failed'):
            recorder.wait_capacity()
    finally:
        gate.set()
        recorder.close()


def test_navigation_samples_are_aligned_with_sensor_frames(tmp_path):
    recorder = ControlledEventSensors(tmp_path / 'event', 100, 200, 300,
                                      [{'id': name} for name in CAMERAS], include_navigation=True)
    recorder.navigation_specs = {'GPS': {}, 'IMU': {}}
    try:
        lidar = np.zeros((1, 4), dtype=np.float32).tobytes()
        vector = SimpleNamespace(x=1., y=2., z=3.)
        for frame in range(79, 161):
            data = measurement(frame, lidar)
            data.latitude, data.longitude, data.altitude = 4., 5., 6.
            data.accelerometer, data.gyroscope, data.compass = vector, vector, .2
            recorder.navigation_callback('GPS', data)
            recorder.navigation_callback('IMU', data)
            recorder._capture('LIDAR_TOP', data)
            if frame % 2 == 0:
                for name in CAMERAS:
                    recorder.camera_callback(name, measurement(frame, bytes((1, 2, 3, 255))))
            recorder.wait_capacity()
        result = recorder.finish()
        anchor = result['frames'][21]
        assert anchor['navigation']['GPS']['frame'] == 100
        assert anchor['navigation']['GPS']['values'] == [4., 5., 6.]
        assert len(anchor['navigation']['IMU']['values']) == 7
    finally:
        recorder.close()


def test_phase_selection_uses_reference_and_rejects_ambiguous_candidates(tmp_path):
    near = np.array([[1., .1, 0., 1.], [1., -.1, 0., 1.]], dtype=np.float32).tobytes()
    opposite = np.array([[-1., .1, 0., 1.], [-1., -.1, 0., 1.]], dtype=np.float32).tobytes()
    recorder = ControlledEventSensors(tmp_path / 'event', 100, 200, 300,
                                      [{'id': name} for name in CAMERAS], phase_reference=near)
    try:
        recorder._phase_callback(0, measurement(78, opposite))
        recorder._phase_callback(1, measurement(78, near))
        recorder.wait_phase_selection()
        assert recorder.phase_selection['selected_sensor'] == 1
    finally:
        recorder.close()
    recorder = ControlledEventSensors(tmp_path / 'ambiguous', 100, 200, 300,
                                      [{'id': name} for name in CAMERAS], phase_reference=near)
    try:
        recorder._phase_callback(0, measurement(78, near + opposite))
        recorder._phase_callback(1, measurement(78, near + opposite))
        with pytest.raises(RuntimeError, match='ambiguous'):
            recorder.wait_phase_selection()
    finally:
        recorder.close()
    recorder = ControlledEventSensors(tmp_path / 'equivalent', 100, 200, 300,
                                      [{'id': name} for name in CAMERAS], phase_reference=near)
    try:
        recorder._phase_callback(0, measurement(78, near))
        recorder._phase_callback(1, measurement(78, near))
        recorder.wait_phase_selection()
        assert recorder.phase_selection['equivalent_matching_candidates']
    finally:
        recorder.close()
