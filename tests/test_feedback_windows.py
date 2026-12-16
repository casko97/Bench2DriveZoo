import hashlib
import json
import threading

import cv2
import numpy as np
import pytest

from feedback_pipeline import CollectionRun, FeedbackStore, TrainingRound
from feedback_pipeline.carla_windows import CarlaWindowCapture, checkpoint_identity, config_from_environment
from feedback_pipeline.window_recorder import AsyncWindowRecorder, CapturedFrame, EncodedFrame, WindowAssembler


def frame(number, missing=None, payload=b'img'):
    return EncodedFrame(number, number / 10, {'x': number}, [], [], {},
                        {'camera': (number, payload)}, missing or [])


def event(number):
    return {'frame': number, 'simulation_time_seconds': number / 10,
            'type': 'collision', 'evidence': {'source': 'COLLISION_STATIC'}}


def test_before_after_and_late_trigger_match_by_frame():
    results = []
    assembler = WindowAssembler(.2, .2, 10000, 4, lambda *args: results.append(args))
    for i in range(7):
        assembler.frame(frame(i))
    assembler.trigger(event(5))
    assembler.frame(frame(7))
    assert len(results) == 1
    _, frames, anchor, before, after, reason = results[0]
    assert [item.number for item in frames] == [3, 4, 5, 6, 7]
    assert anchor == .5 and before == pytest.approx(.2) and after == pytest.approx(.2)
    assert reason is None


def test_trigger_can_arrive_before_its_frame():
    results = []
    assembler = WindowAssembler(.1, .1, 10000, 4, lambda *args: results.append(args))
    assembler.frame(frame(1))
    assembler.trigger(event(2))
    assembler.frame(frame(2))
    assembler.frame(frame(3))
    assert [item.number for item in results[0][1]] == [1, 2, 3]
    assert results[0][-1] is None


def test_preflight_alignment_extends_window_for_candidate_history_and_horizon():
    results = []
    assembler = WindowAssembler(2.5, .1, 100000, 4, lambda *args: results.append(args),
                                align_preflight_anchor=True)
    for i in range(43):
        assembler.frame(frame(i))
    trigger = event(42)
    trigger['_preflight'] = {'status': 'sampled', 'frame': 25, 'simulation_time_seconds': 2.5}
    assembler.trigger(trigger)
    for i in range(43, 55):
        assembler.frame(frame(i))
    assert not results
    assembler.frame(frame(55))
    _, frames, _, before, after, reason = results[0]
    assert (frames[0].number, frames[-1].number) == (15, 55)
    assert before == pytest.approx(2.7) and after == pytest.approx(1.3)
    assert reason is None


def test_preflight_extension_does_not_invent_evicted_history():
    results = []
    assembler = WindowAssembler(1, .1, 30, 4, lambda *args: results.append(args),
                                align_preflight_anchor=True)
    for i in range(43):
        assembler.frame(frame(i))
    trigger = event(42)
    trigger['_preflight'] = {'status': 'sampled', 'frame': 25, 'simulation_time_seconds': 2.5}
    assembler.trigger(trigger)
    assembler.frame(frame(43))
    assert results and results[0][-1] == 'window buffer memory limit reached'


def test_route_end_missing_frames_and_sensor_gaps_are_incomplete():
    results = []
    assembler = WindowAssembler(.1, .2, 10000, 4, lambda *args: results.append(args))
    assembler.frame(frame(1))
    assembler.frame(frame(2))
    assembler.trigger(event(2))
    assembler.frame(frame(4))
    assert results[0][-1] == 'missing simulation frames'
    assembler.frame(frame(5, missing=['camera absent']))
    assembler.trigger(event(5))
    assembler.finish()
    assert results[1][-1] == 'route ended before window was complete'


def test_buffer_budget_and_pending_limit_are_bounded():
    results = []
    assembler = WindowAssembler(1, 1, 4, 1, lambda *args: results.append(args))
    assembler.frame(frame(1, payload=b'1234'))
    assembler.frame(frame(2, payload=b'5678'))
    assert assembler.buffer_bytes == 4 and [f.number for f in assembler.buffer] == [2]
    assembler.trigger(event(2))
    assembler.trigger(event(2))
    assert results[0][-1] == 'pending event limit reached'
    assert len(assembler.pending) == 1


def test_pending_windows_do_not_hold_unbounded_evicted_history():
    results = []
    assembler = WindowAssembler(.1, 1, 8, 4, lambda *args: results.append(args))
    assembler.frame(frame(1, payload=b'1234'))
    assembler.frame(frame(2, payload=b'5678'))
    assembler.trigger(event(2))
    assembler.frame(frame(3, payload=b'9012'))
    assert results[0][-1] == 'window buffer memory limit reached'
    assert not assembler.pending and assembler.buffer_bytes <= 8


def test_rolling_only_history_is_evicted_before_failing_active_window():
    results = []
    assembler = WindowAssembler(.1, .1, 16, 4, lambda *args: results.append(args))
    for i in range(1, 5):
        assembler.frame(frame(i, payload=b'1234'))
    trigger = event(4)
    trigger['_preflight_candidates'] = {'samples': [{'report_bytes': b'abc'}]}
    assembler.trigger(trigger)
    assert not results
    assert [f.number for f in assembler.buffer] == [2, 3, 4]
    assembler.frame(frame(5, payload=b'1234'))
    assert len(results) == 1
    assert [f.number for f in results[0][1]] == [3, 4, 5]
    assert results[0][-1] is None


def test_async_recorder_persists_event_frames_and_anchor(tmp_path):
    round_data = TrainingRound('round')
    run_data = CollectionRun('run', round_id='round')
    recorder = AsyncWindowRecorder(tmp_path, round_data, run_data, before=.1, after=.1, queue_size=10)
    for number in (1, 2):
        image = np.full((2, 2, 4), number, dtype=np.uint8)
        recorder.frame(CapturedFrame(number, number / 10, {'x': number}, [], [],
            {'temporal_bev_captured': False}, {'CAM_FRONT': (number, image)}))
    recorder.trigger(event(2))
    recorder.frame(CapturedFrame(3, .3, {'x': 3}, [], [], {},
                                 {'CAM_FRONT': (3, np.zeros((2, 2, 4), dtype=np.uint8))}))
    recorder.close()
    assert recorder.completed_window_count == 1
    with FeedbackStore(tmp_path) as store:
        window = store.get(store.list_ids('event_window')[0])
        assert window.status == 'complete'
        assert window.frame_ids == ['run:1', 'run:2', 'run:3']
        assert store.get(window.trigger_id).frame_id == 'run:2'
        data = store.read_artifact(store.get('run:1').artifacts['CAM_FRONT'])
        decoded = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_UNCHANGED)
        assert np.array_equal(decoded, np.full((2, 2, 4), 1, dtype=np.uint8))
        anchor = store.get(store.list_ids('anchor')[0])
        assert anchor.frame_id == 'run:1' and anchor.metadata['replay_verified'] is False


def test_async_recorder_persists_missing_trigger_frame_as_failed(tmp_path):
    recorder = AsyncWindowRecorder(tmp_path, TrainingRound('r'), CollectionRun('run', round_id='r'),
                                   before=1, after=1)
    recorder.trigger(event(42))
    recorder.close()
    assert recorder.completed_window_count == 0 and recorder.failed_window_count == 1
    with FeedbackStore(tmp_path) as store:
        window = store.get(store.list_ids('event_window')[0])
        assert window.status == 'failed' and window.reason
        placeholder = store.get(store.get(window.trigger_id).frame_id)
        assert placeholder.status == 'failed' and placeholder.metadata['placeholder'] is True


def test_persistence_failure_does_not_signal_completed_window(tmp_path, monkeypatch):
    def fail_persist(self, *args):
        raise OSError('simulated storage failure')
    monkeypatch.setattr(AsyncWindowRecorder, '_persist', fail_persist)
    recorder = AsyncWindowRecorder(tmp_path, TrainingRound('r'), CollectionRun('run', round_id='r'),
                                   before=0, after=0, queue_size=4)
    recorder.frame(CapturedFrame(1, .1, {}, [], [], {}, {}))
    recorder.trigger(event(1))
    with pytest.raises(RuntimeError, match='recorder failed'):
        recorder.close()
    assert recorder.completed_window_count == 0


def test_saturated_writer_drops_frames_without_blocking(tmp_path, monkeypatch):
    entered, release = threading.Event(), threading.Event()
    original = AsyncWindowRecorder._encode

    def slow_encode(item):
        entered.set()
        assert release.wait(5)
        return original(item)

    monkeypatch.setattr(AsyncWindowRecorder, '_encode', staticmethod(slow_encode))
    recorder = AsyncWindowRecorder(tmp_path, TrainingRound('r'), CollectionRun('run', round_id='r'),
                                   queue_size=1)
    item = CapturedFrame(1, .1, {}, [], [], {}, {})
    try:
        assert recorder.frame(item)
        assert entered.wait(5)
        assert recorder.frame(item)
        assert not recorder.frame(item)
        assert recorder.dropped_frames == 1
    finally:
        release.set()
        recorder.close()


def test_existing_round_cannot_change_its_checkpoint(tmp_path):
    first = AsyncWindowRecorder(tmp_path, TrainingRound('r', policy_checkpoint={'sha256': 'a'}),
                                CollectionRun('run-1', round_id='r'))
    first.close()
    second = AsyncWindowRecorder(tmp_path, TrainingRound('r', policy_checkpoint={'sha256': 'b'}),
                                 CollectionRun('run-2', round_id='r'))
    with pytest.raises(RuntimeError, match='recorder failed'):
        second.close()
    with FeedbackStore(tmp_path) as store:
        assert store.get('r').policy_checkpoint == {'sha256': 'a'}
        assert store.list_ids('collection_run') == ['run-1']


def test_config_rejects_unknown_and_invalid_values(tmp_path, monkeypatch):
    config = {'before_seconds': 1, 'after_seconds': 1, 'max_buffer_mib': 2,
              'writer_queue_frames': 2, 'max_pending_events': 4, 'actor_radius_m': 60,
              'record': {'cameras': ['bev'], 'sensors': [], 'ego_state': True,
                         'actor_states': True, 'traffic_lights': False,
                         'policy_outputs': True, 'previous_controls': False}}
    path = tmp_path / 'window.json'
    monkeypatch.setenv('FEEDBACK_WINDOW_CONFIG', str(path))
    path.write_text(json.dumps(config))
    assert config_from_environment() == config
    config['writer_queue_frames'] = 0
    path.write_text(json.dumps(config))
    with pytest.raises(ValueError):
        config_from_environment()
    config['writer_queue_frames'] = 2
    for cameras in (['bev', 'bev'], ['unknown']):
        config['record']['cameras'] = cameras
        path.write_text(json.dumps(config))
        with pytest.raises(ValueError, match='cameras'):
            config_from_environment()
    config['record']['cameras'] = []
    config['record']['ego_state'] = 1
    path.write_text(json.dumps(config))
    with pytest.raises(ValueError, match='ego_state'):
        config_from_environment()


def test_checkpoint_identity_includes_content_hash(tmp_path):
    path = tmp_path / 'policy.pth'
    path.write_bytes(b'checkpoint')
    identity = checkpoint_identity(str(path))
    assert identity['size_bytes'] == 10
    assert identity['sha256'] == hashlib.sha256(b'checkpoint').hexdigest()


def test_capture_selects_only_configured_data():
    from types import SimpleNamespace
    captured = []
    capture = CarlaWindowCapture.__new__(CarlaWindowCapture)
    capture.config = {'actor_radius_m': 10, 'record': {'cameras': ['bev'], 'sensors': [],
        'ego_state': False, 'actor_states': False, 'traffic_lights': False,
        'policy_outputs': False, 'previous_controls': False}}
    capture.world = SimpleNamespace(get_snapshot=lambda: SimpleNamespace(
        frame=4, timestamp=SimpleNamespace(elapsed_seconds=0.2)))
    capture.ego = SimpleNamespace(get_location=lambda: None)
    capture.agent = SimpleNamespace(ckpt_path='policy')
    capture.recorder = SimpleNamespace(frame=captured.append)
    image = np.zeros((2, 2, 4), dtype=np.uint8)
    capture.capture({'bev': (4, image), 'CAM_FRONT': (4, image)}, [{'steer': 0}], object())
    result = captured[0]
    assert list(result.sensors) == ['bev']
    assert result.missing == [] and result.ego == {} and result.actors == []
    assert 'previous_controls' not in result.context and 'planned_trajectories' not in result.context
    assert 'ego_control_observed' not in result.context and 'policy_command' not in result.context
    assert result.sensors['bev'][1] is not image
    assert result.context['camera_pose_observations']['bev']['reason'] == 'registered_camera_actor_unavailable'


def test_capture_and_encode_lidar_without_json_expansion():
    from types import SimpleNamespace
    from feedback_pipeline.lidar_capture import decode_lidar_points
    captured = []
    capture = CarlaWindowCapture.__new__(CarlaWindowCapture)
    capture.config = {'actor_radius_m': 10, 'record': {'cameras': [], 'sensors': ['LIDAR_TOP'],
        'ego_state': False, 'actor_states': False, 'traffic_lights': False,
        'policy_outputs': False, 'previous_controls': False}}
    capture.world = SimpleNamespace(get_snapshot=lambda: SimpleNamespace(
        frame=4, timestamp=SimpleNamespace(elapsed_seconds=0.2)))
    capture.ego = SimpleNamespace(get_location=lambda: None)
    capture.agent = SimpleNamespace(ckpt_path='policy')
    capture.recorder = SimpleNamespace(frame=captured.append)
    points = np.array([[1., 2., 3., .5]], dtype=np.float32)
    capture.capture({'LIDAR_TOP': (4, points)}, [], None)
    assert captured[0].missing == [] and 'LIDAR_TOP' not in captured[0].context['sensor_values']
    encoded = AsyncWindowRecorder._encode(captured[0])
    assert decode_lidar_points(encoded.sensors['LIDAR_TOP'][1]).tobytes() == points.tobytes()


def test_lidar_window_artifact_roundtrip(tmp_path):
    from feedback_pipeline.lidar_capture import decode_lidar_points
    points = np.array([[1., 2., 3., .5]], dtype=np.float32)
    recorder = AsyncWindowRecorder(tmp_path, TrainingRound('r'), CollectionRun('run', round_id='r'),
                                   before=0, after=0, queue_size=4)
    assert recorder.frame(CapturedFrame(1, .1, {}, [], [], {}, {'LIDAR_TOP': (1, points)}))
    recorder.trigger(event(1))
    recorder.close()
    with FeedbackStore(tmp_path) as store:
        ref = store.get('run:1').artifacts['LIDAR_TOP']
        assert ref.media_type == 'application/x-npy'
        assert decode_lidar_points(store.read_artifact(ref)).tobytes() == points.tobytes()


def test_capture_distinguishes_observed_control_from_policy_command():
    from types import SimpleNamespace
    def control(steer, throttle, brake, manual_gear_shift):
        return SimpleNamespace(steer=steer, throttle=throttle, brake=brake,
            reverse=False, hand_brake=False, gear=1, manual_gear_shift=manual_gear_shift)
    observed = control(-0.2, 0.1, 0.0, False)
    command = control(0.4, 0.6, 0.0, True)
    captured = []
    capture = CarlaWindowCapture.__new__(CarlaWindowCapture)
    capture.config = {'actor_radius_m': 10, 'record': {'cameras': [], 'sensors': [],
        'ego_state': True, 'actor_states': False, 'traffic_lights': False,
        'policy_outputs': True, 'previous_controls': False}}
    capture.world = SimpleNamespace(get_snapshot=lambda: SimpleNamespace(
        frame=4, timestamp=SimpleNamespace(elapsed_seconds=0.2)))
    capture.ego = SimpleNamespace(get_location=lambda: None, get_control=lambda: observed)
    capture.agent = SimpleNamespace(ckpt_path='policy', pid_metadata={})
    capture.recorder = SimpleNamespace(frame=captured.append)
    # State collection is separately tested; isolate control timing here.
    import feedback_pipeline.carla_windows as windows
    from unittest.mock import patch
    with patch.object(windows, 'state', return_value={}):
        capture.capture({}, [], command, control(0.5, 0.6, 0.0, False))
    command.steer = 0.8
    context = captured[0].context
    assert context['ego_control_observed']['steer'] == -0.2
    assert context['ego_control_observed']['manual_gear_shift'] is False
    assert context['policy_command']['steer'] == 0.4
    assert context['policy_command']['manual_gear_shift'] is True
    assert context['benchmark_submitted_command']['steer'] == 0.5
    assert context['benchmark_submitted_command']['manual_gear_shift'] is False


def test_control_fields_survive_event_window_persistence(tmp_path, monkeypatch):
    from types import SimpleNamespace
    import feedback_pipeline.carla_windows as windows
    monkeypatch.setattr(windows, 'state', lambda actor: {})
    observed = SimpleNamespace(steer=0.1, throttle=0.2, brake=0.0,
        reverse=False, hand_brake=False, gear=1, manual_gear_shift=False)
    command = SimpleNamespace(steer=0.3, throttle=0.4, brake=0.0,
        reverse=False, hand_brake=False, gear=1, manual_gear_shift=True)
    submitted = SimpleNamespace(steer=0.3, throttle=0.4, brake=0.0,
        reverse=False, hand_brake=False, gear=1, manual_gear_shift=False)
    snapshot = SimpleNamespace(frame=1, timestamp=SimpleNamespace(elapsed_seconds=0.1))
    capture = CarlaWindowCapture.__new__(CarlaWindowCapture)
    capture.config = {'actor_radius_m': 10, 'record': {'cameras': [], 'sensors': [],
        'ego_state': True, 'actor_states': False, 'traffic_lights': False,
        'policy_outputs': True, 'previous_controls': False}}
    capture.world = SimpleNamespace(get_snapshot=lambda: snapshot)
    capture.ego = SimpleNamespace(get_location=lambda: None, get_control=lambda: observed)
    capture.agent = SimpleNamespace(ckpt_path='policy', pid_metadata={})
    capture.recorder = AsyncWindowRecorder(tmp_path, TrainingRound('round'),
        CollectionRun('run', round_id='round'), before=.1, after=.1, queue_size=10)
    try:
        capture.capture({}, [], command, submitted)
        capture.recorder.trigger(event(2))
        for n in (2, 3):
            snapshot.frame, snapshot.timestamp.elapsed_seconds = n, n / 10
            capture.capture({}, [], command, submitted)
    finally:
        capture.recorder.close()
    with FeedbackStore(tmp_path) as store:
        window = store.get(store.list_ids('event_window')[0])
        assert window.status == 'complete'
        saved = store.get('run:2').policy_context
        assert saved['ego_control_observed']['steer'] == 0.1
        assert saved['policy_command']['steer'] == 0.3
        assert saved['policy_command']['manual_gear_shift'] is True
        assert saved['benchmark_submitted_command']['manual_gear_shift'] is False


def test_capture_records_available_seed_provenance(monkeypatch):
    from types import SimpleNamespace
    import feedback_pipeline.carla_windows as windows
    for key, value in {'FEEDBACK_RANDOM_SEED': '17', 'PYTHONHASHSEED': '17',
                       'TRAFFIC_MANAGER_SEED': '3', 'CARLA_SENSOR_NOISE_SEED': '4'}.items():
        monkeypatch.setenv(key, value)
    saved = {}
    def recorder(root, round_data, run_data, **kwargs):
        saved['run'] = run_data
        return object()
    monkeypatch.setattr(windows, 'AsyncWindowRecorder', recorder)
    agent = SimpleNamespace(ckpt_path=None, config_path=None, sensors=lambda: [])
    monitor = SimpleNamespace(global_mode='once', policies={})
    world = SimpleNamespace(get_map=lambda: SimpleNamespace(name='Town01'),
                            get_settings=lambda: SimpleNamespace(fixed_delta_seconds=.05))
    config = {'before_seconds': 1, 'after_seconds': 1, 'max_buffer_mib': 4,
              'writer_queue_frames': 2, 'max_pending_events': 1}
    windows.CarlaWindowCapture('/tmp/not-used', agent, SimpleNamespace(name='test'),
                               0, 0, world, None, config, monitor, scenario_seed=2000)
    assert saved['run'].seeds == {'traffic_manager': '3', 'gnss_imu': '4',
        'process_random_seed': '17', 'python_hash_seed': '17', 'scenario_runner': 2000}


def test_capture_links_preflight_report_to_collection_run(monkeypatch):
    from types import SimpleNamespace
    import feedback_pipeline.carla_windows as windows
    saved = {}
    def recorder(root, round_data, run_data, **kwargs):
        saved['run'] = run_data
        return object()
    monkeypatch.setattr(windows, 'AsyncWindowRecorder', recorder)
    agent = SimpleNamespace(ckpt_path=None, config_path=None, sensors=lambda: [])
    monitor = SimpleNamespace(global_mode='once', policies={})
    world = SimpleNamespace(get_map=lambda: SimpleNamespace(name='Town02'),
                            get_settings=lambda: SimpleNamespace(fixed_delta_seconds=.05))
    config = {'before_seconds': 1, 'after_seconds': 1, 'max_buffer_mib': 4,
              'writer_queue_frames': 2, 'max_pending_events': 1}
    ref = {'path': '/run/checkpoint_preflight/route-0-rep-0.json', 'sha256': 'abc',
           'status': 'unsupported', 'checkpoint_capture_allowed': False}
    windows.CarlaWindowCapture('/tmp/not-used', agent, SimpleNamespace(name='test'),
                               0, 0, world, None, config, monitor, checkpoint_preflight=ref)
    assert saved['run'].metadata['checkpoint_preflight'] == ref


def test_raw_image_budget_counts_inflight_encoder_and_drops_without_blocking(tmp_path, monkeypatch):
    entered, release = threading.Event(), threading.Event()
    original = AsyncWindowRecorder._encode
    def slow_encode(item):
        entered.set()
        assert release.wait(5)
        return original(item)
    monkeypatch.setattr(AsyncWindowRecorder, '_encode', staticmethod(slow_encode))
    recorder = AsyncWindowRecorder(tmp_path, TrainingRound('r'), CollectionRun('run', round_id='r'),
                                   queue_size=4, max_raw_bytes=4)
    image = np.zeros((2, 2), dtype=np.uint8)
    item = CapturedFrame(1, .1, {}, [], [], {}, {'CAM_FRONT': (1, image)})
    try:
        assert recorder.frame(item)
        assert entered.wait(5)
        assert recorder.raw_bytes_in_use == 4
        assert not recorder.frame(item)
        assert recorder.dropped_frames == recorder.raw_budget_dropped_frames == 1
        assert recorder.peak_raw_bytes == 4
    finally:
        release.set()
        recorder.close()
    assert recorder.raw_bytes_in_use == 0


def test_failed_writer_releases_queued_raw_image_accounting(tmp_path, monkeypatch):
    entered, release = threading.Event(), threading.Event()
    def failing_encode(item):
        entered.set()
        assert release.wait(5)
        raise RuntimeError('encoding failed')
    monkeypatch.setattr(AsyncWindowRecorder, '_encode', staticmethod(failing_encode))
    recorder = AsyncWindowRecorder(tmp_path, TrainingRound('r'), CollectionRun('run', round_id='r'),
                                   queue_size=4, max_raw_bytes=8)
    image = np.zeros((2, 2), dtype=np.uint8)
    item = CapturedFrame(1, .1, {}, [], [], {}, {'CAM_FRONT': (1, image)})
    assert recorder.frame(item)
    assert entered.wait(5)
    assert recorder.frame(item)
    assert recorder.raw_bytes_in_use == 8
    release.set()
    with pytest.raises(RuntimeError, match='recorder failed'):
        recorder.close()
    assert recorder.raw_bytes_in_use == 0


def test_completed_window_respects_checkpoint_and_image_byte_budget():
    results = []
    assembler = WindowAssembler(0, 0, 4, 4, lambda *args: results.append(args))
    assembler.frame(frame(1, payload=b'12'))
    trigger = event(1)
    trigger['_checkpoint'] = {'recipe_bytes': b'abcd'}
    assembler.trigger(trigger)
    assert results[0][-1] == 'window buffer memory limit reached'


def test_raw_budget_drop_leaves_missing_trigger_window_failed(tmp_path, monkeypatch):
    entered, release = threading.Event(), threading.Event()
    original = AsyncWindowRecorder._encode
    def slow_encode(item):
        entered.set()
        assert release.wait(5)
        return original(item)
    monkeypatch.setattr(AsyncWindowRecorder, '_encode', staticmethod(slow_encode))
    recorder = AsyncWindowRecorder(tmp_path, TrainingRound('r'), CollectionRun('run', round_id='r'),
                                   before=.1, after=0, queue_size=4, max_raw_bytes=4)
    image = np.zeros((2, 2), dtype=np.uint8)
    assert recorder.frame(CapturedFrame(1, .1, {}, [], [], {}, {'CAM_FRONT': (1, image)}))
    assert entered.wait(5)
    assert not recorder.frame(CapturedFrame(2, .2, {}, [], [], {}, {'CAM_FRONT': (2, image)}))
    recorder.trigger(event(2))
    release.set()
    recorder.close()
    with FeedbackStore(tmp_path) as store:
        window = store.get(store.list_ids('event_window')[0])
        assert window.status == 'failed'
        assert window.metadata['raw_budget_dropped_frames'] == 1
        assert window.metadata['raw_budget_bytes'] == window.metadata['peak_raw_bytes'] == 4
        assert store.get(store.get(window.trigger_id).frame_id).status == 'failed'


def test_optional_raw_queue_budget_validated(tmp_path, monkeypatch):
    config = {'before_seconds': 1, 'after_seconds': 1, 'max_buffer_mib': 2,
              'writer_queue_frames': 2, 'max_writer_queue_mib': 1.5,
              'max_pending_events': 4, 'actor_radius_m': 60,
              'record': {'cameras': [], 'sensors': [], 'ego_state': True,
                         'actor_states': True, 'traffic_lights': False,
                         'policy_outputs': True, 'previous_controls': False}}
    path = tmp_path / 'window.json'
    monkeypatch.setenv('FEEDBACK_WINDOW_CONFIG', str(path))
    path.write_text(json.dumps(config))
    assert config_from_environment()['max_writer_queue_mib'] == 1.5
    for value in (0, -1, True, float('nan')):
        config['max_writer_queue_mib'] = value
        path.write_text(json.dumps(config))
        with pytest.raises(ValueError):
            config_from_environment()


def test_optional_backpressure_timeout_validation(tmp_path, monkeypatch):
    config = {'before_seconds': 1, 'after_seconds': 1, 'max_buffer_mib': 2,
              'writer_queue_frames': 2, 'writer_backpressure_timeout_seconds': 5,
              'max_pending_events': 4, 'actor_radius_m': 60,
              'record': {'cameras': [], 'sensors': [], 'ego_state': False,
                         'actor_states': False, 'traffic_lights': False,
                         'policy_outputs': False, 'previous_controls': False}}
    path = tmp_path / 'window.json'
    monkeypatch.setenv('FEEDBACK_WINDOW_CONFIG', str(path))
    path.write_text(json.dumps(config))
    assert config_from_environment()['writer_backpressure_timeout_seconds'] == 5
    for value in (0, -1, True, float('nan')):
        config['writer_backpressure_timeout_seconds'] = value
        path.write_text(json.dumps(config))
        with pytest.raises(ValueError):
            config_from_environment()


def test_backpressure_rejects_asynchronous_world():
    from types import SimpleNamespace
    world = SimpleNamespace(get_settings=lambda: SimpleNamespace(synchronous_mode=False))
    with pytest.raises(ValueError, match='synchronous'):
        CarlaWindowCapture(None, None, None, 0, 0, world, None,
                           {'writer_backpressure_timeout_seconds': 1}, None)


def test_writer_failure_does_not_keep_image_alive_in_traceback(tmp_path, monkeypatch):
    import gc
    import weakref
    def failing_encode(item):
        try:
            raise ValueError('underlying image failure')
        except ValueError as exc:
            raise RuntimeError('encoding failed') from exc
    monkeypatch.setattr(AsyncWindowRecorder, '_encode', staticmethod(failing_encode))
    recorder = AsyncWindowRecorder(tmp_path, TrainingRound('r'), CollectionRun('run', round_id='r'),
                                   queue_size=4, max_raw_bytes=4)
    image = np.zeros((2, 2), dtype=np.uint8)
    reference = weakref.ref(image)
    assert recorder.frame(CapturedFrame(1, .1, {}, [], [], {}, {'CAM_FRONT': (1, image)}))
    del image
    with pytest.raises(RuntimeError, match='recorder failed'):
        recorder.close()
    gc.collect()
    assert reference() is None
    assert 'encoding failed' in recorder.error_traceback
    assert 'underlying image failure' in recorder.error_traceback


def test_controlled_backpressure_waits_without_dropping(tmp_path, monkeypatch):
    from feedback_pipeline.controlled_backpressure import enqueue_with_backpressure
    entered, release, completed = threading.Event(), threading.Event(), threading.Event()
    original = AsyncWindowRecorder._encode
    def slow_encode(item):
        entered.set()
        assert release.wait(5)
        return original(item)
    monkeypatch.setattr(AsyncWindowRecorder, '_encode', staticmethod(slow_encode))
    recorder = AsyncWindowRecorder(tmp_path, TrainingRound('r'), CollectionRun('run', round_id='r'),
                                   queue_size=2, max_raw_bytes=4)
    image = np.zeros((2, 2), dtype=np.uint8)
    item = CapturedFrame(1, .1, {}, [], [], {}, {'CAM_FRONT': (1, image)})
    assert recorder.frame(item)
    assert entered.wait(5)
    def enqueue():
        enqueue_with_backpressure(recorder, item, timeout=5)
        completed.set()
    thread = threading.Thread(target=enqueue)
    thread.start()
    assert not completed.wait(.1)
    release.set()
    thread.join(5)
    assert completed.is_set()
    recorder.close()
    assert recorder.dropped_frames == 0
    assert recorder.peak_raw_bytes == 4


def test_capture_backpressure_waits_for_slow_window_persistence(tmp_path, monkeypatch):
    from types import SimpleNamespace
    entered, release, completed = threading.Event(), threading.Event(), threading.Event()
    original = AsyncWindowRecorder._persist
    def slow_persist(self, *args):
        entered.set()
        assert release.wait(5)
        return original(self, *args)
    monkeypatch.setattr(AsyncWindowRecorder, '_persist', slow_persist)
    capture = CarlaWindowCapture.__new__(CarlaWindowCapture)
    capture.config = {'writer_backpressure_timeout_seconds': 5, 'actor_radius_m': 1,
        'record': {'cameras': ['CAM_FRONT'], 'sensors': [], 'ego_state': False,
                   'actor_states': False, 'traffic_lights': False,
                   'policy_outputs': False, 'previous_controls': False}}
    snapshot = SimpleNamespace(frame=1, timestamp=SimpleNamespace(elapsed_seconds=.1))
    capture.world = SimpleNamespace(get_snapshot=lambda: snapshot)
    capture.ego = SimpleNamespace(get_location=lambda: None)
    capture.agent = SimpleNamespace(ckpt_path=None)
    capture.backpressure_wait_count = 0
    capture.backpressure_wait_seconds = capture.backpressure_max_wait_seconds = 0.0
    capture.recorder = AsyncWindowRecorder(tmp_path, TrainingRound('r'), CollectionRun('run', round_id='r'),
                                            before=0, after=0, queue_size=1, max_raw_bytes=4)
    image = np.zeros((2, 2), dtype=np.uint8)
    try:
        capture.capture({'CAM_FRONT': (1, image)}, [])
        capture.recorder.trigger(event(1))
        assert entered.wait(5)
        snapshot.frame, snapshot.timestamp.elapsed_seconds = 2, .2
        capture.capture({'CAM_FRONT': (2, image)}, [])
        snapshot.frame, snapshot.timestamp.elapsed_seconds = 3, .3
        def capture_next():
            capture.capture({'CAM_FRONT': (3, image)}, [])
            completed.set()
        thread = threading.Thread(target=capture_next)
        thread.start()
        assert not completed.wait(.1)
        release.set()
        thread.join(5)
        assert completed.is_set()
        assert capture.recorder.dropped_frames == 0
        assert capture.backpressure_wait_count == 1
        assert capture.backpressure_wait_seconds >= .1
    finally:
        release.set()
        capture.recorder.close()
    assert capture.recorder.persistence_count == 1
    assert capture.recorder.persistence_seconds >= .1
    assert capture.recorder.drops_during_persistence == 0


def test_drops_during_persistence_are_counted(tmp_path, monkeypatch):
    entered, release = threading.Event(), threading.Event()
    original = AsyncWindowRecorder._persist
    def slow_persist(self, *args):
        entered.set()
        assert release.wait(5)
        return original(self, *args)
    monkeypatch.setattr(AsyncWindowRecorder, '_persist', slow_persist)
    recorder = AsyncWindowRecorder(tmp_path, TrainingRound('r'), CollectionRun('run', round_id='r'),
                                   before=0, after=0, queue_size=1, max_raw_bytes=4)
    image = np.zeros((2, 2), dtype=np.uint8)
    try:
        assert recorder.frame(CapturedFrame(1, .1, {}, [], [], {}, {'CAM_FRONT': (1, image)}))
        recorder.trigger(event(1))
        assert entered.wait(5)
        assert recorder.completed_window_count == 0
        assert recorder.frame(CapturedFrame(2, .2, {}, [], [], {}, {'CAM_FRONT': (2, image)}))
        assert not recorder.frame(CapturedFrame(3, .3, {}, [], [], {}, {'CAM_FRONT': (3, image)}))
        assert recorder.drops_during_persistence == recorder.dropped_frames == 1
    finally:
        release.set()
        recorder.close()
    assert recorder.persistence_count == 1


def test_backpressure_times_out_without_counting_a_drop(tmp_path, monkeypatch):
    from feedback_pipeline.controlled_backpressure import enqueue_with_backpressure
    entered, release = threading.Event(), threading.Event()
    original = AsyncWindowRecorder._encode
    def slow_encode(item):
        entered.set()
        assert release.wait(5)
        return original(item)
    monkeypatch.setattr(AsyncWindowRecorder, '_encode', staticmethod(slow_encode))
    recorder = AsyncWindowRecorder(tmp_path, TrainingRound('r'), CollectionRun('run', round_id='r'),
                                   queue_size=1, max_raw_bytes=4)
    image = np.zeros((2, 2), dtype=np.uint8)
    item = CapturedFrame(1, .1, {}, [], [], {}, {'CAM_FRONT': (1, image)})
    try:
        recorder.frame(item)
        assert entered.wait(5)
        with pytest.raises(TimeoutError):
            enqueue_with_backpressure(recorder, item, timeout=.03)
        assert recorder.dropped_frames == 0
        oversized = CapturedFrame(2, .2, {}, [], [], {}, {'CAM_FRONT': (2, np.zeros((3, 3), dtype=np.uint8))})
        with pytest.raises(ValueError, match='exceeds'):
            enqueue_with_backpressure(recorder, oversized)
    finally:
        release.set()
        recorder.close()
