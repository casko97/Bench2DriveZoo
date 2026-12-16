from types import SimpleNamespace
import json
import pytest
from feedback_pipeline.controlled_camera_capture import ControlledCameraCapture, default_camera_configs


class Blueprint:
    def set_attribute(self, key, value):
        pass


class Sensor:
    def listen(self, callback):
        self.callback = callback
    def stop(self):
        pass
    def destroy(self):
        pass


class World:
    def __init__(self):
        self.sensors = []
    def get_blueprint_library(self):
        return SimpleNamespace(find=lambda name: Blueprint())
    def spawn_actor(self, *args, **kwargs):
        sensor = Sensor()
        self.sensors.append(sensor)
        return sensor
    def tick(self):
        pass
    def emit(self, frame):
        class Image:
            def __init__(self, value):
                self.frame = value
                self.raw_data = str(value).encode()
                self.timestamp = value * .05
                self.transform = SimpleNamespace(location=SimpleNamespace(x=1., y=2., z=3.),
                                                 rotation=SimpleNamespace(pitch=0., yaw=4., roll=0.))
            def save_to_disk(self, path):
                from pathlib import Path
                Path(path).write_bytes(str(self.frame).encode())
        for sensor in self.sensors:
            sensor.callback(Image(frame))


def fake_carla():
    return SimpleNamespace(Location=lambda **kwargs: kwargs, Rotation=lambda **kwargs: kwargs,
                           Transform=lambda *args: args)


def test_capture_writes_synchronized_manifest_and_digests(tmp_path):
    world = World()
    cap = ControlledCameraCapture(world, object(), fake_carla(), tmp_path / 'recording')
    for frame in (10, 11):
        world.emit(frame)
        cap.observe(SimpleNamespace(frame=frame, timestamp=SimpleNamespace(elapsed_seconds=frame * .05)), 'prefix')
    result = cap.finish()
    assert [row['frame'] for row in result['frames']] == [10, 11]
    assert set(result['frames'][0]['images']) == {'front', 'overhead'}
    assert json.loads((tmp_path / 'recording' / 'manifest.json').read_text()) == result
    cap.close()


def test_capture_rejects_missing_or_nonconsecutive_frames(tmp_path):
    world = World()
    cap = ControlledCameraCapture(world, object(), fake_carla(), tmp_path / 'recording')
    world.emit(1)
    cap.observe(SimpleNamespace(frame=1, timestamp=SimpleNamespace(elapsed_seconds=.05)), 'prefix')
    with pytest.raises(ValueError, match='nonconsecutive'):
        cap.observe(SimpleNamespace(frame=3, timestamp=SimpleNamespace(elapsed_seconds=.15)), 'prefix')
    world.emit(1)
    result = cap.finish()
    assert result['identical_duplicate_callbacks'] == {'front': 1, 'overhead': 1}


def test_capture_rejects_conflicting_duplicate(tmp_path):
    world = World()
    cap = ControlledCameraCapture(world, object(), fake_carla(), tmp_path / 'recording')
    world.emit(1)
    cap.observe(SimpleNamespace(frame=1, timestamp=SimpleNamespace(elapsed_seconds=.05)), 'prefix')
    from pathlib import Path
    image = SimpleNamespace(frame=1, raw_data=b'different', save_to_disk=lambda path: Path(path).write_bytes(b'different'))
    world.sensors[0].callback(image)
    with pytest.raises(RuntimeError, match='conflicting or missing target'):
        cap.finish()
    diagnostic = json.loads((tmp_path / 'recording' / 'diagnostics.json').read_text())
    assert diagnostic['cameras']['front']['conflicting_targets'] == [1]
    assert (tmp_path / 'recording' / 'front_duplicates' / '0000000001_002.png').read_bytes() == b'different'


def test_capture_records_sensor_measurement_metadata_when_requested(tmp_path):
    world = World()
    cap = ControlledCameraCapture(world, object(), fake_carla(), tmp_path / 'recording', capture_metadata=True)
    world.emit(5)
    cap.observe(SimpleNamespace(frame=5, timestamp=SimpleNamespace(elapsed_seconds=.25)), 'prefix')
    row = cap.finish()['frames'][0]['images']['front']['measurement_metadata']
    assert row == {'timestamp': .25, 'location': [1., 2., 3.], 'rotation': [0., 4., 0.]}


def test_arrival_timing_does_not_make_identical_duplicates_conflict(tmp_path):
    world = World()
    cap = ControlledCameraCapture(world, object(), fake_carla(), tmp_path / 'recording',
                                  capture_metadata=True, capture_arrival_time=True)
    world.emit(5)
    cap.observe(SimpleNamespace(frame=5, timestamp=SimpleNamespace(elapsed_seconds=.25)), 'prefix')
    world.emit(5)
    manifest = cap.finish(post_sequence_flush_ticks=3)
    assert manifest['frames'][0]['images']['front']['measurement_metadata']['arrival_monotonic_ns'] > 0
    assert manifest['identical_duplicate_callbacks']['front'] == 1
    assert manifest['post_sequence_flush_ticks'] == 3


def test_custom_camera_capture_waits_for_writes(tmp_path):
    world = World()
    cap = ControlledCameraCapture(world, object(), fake_carla(), tmp_path / 'recording',
                                  camera_configs=default_camera_configs())
    world.emit(5)
    cap.observe(SimpleNamespace(frame=5, timestamp=SimpleNamespace(elapsed_seconds=.25)), 'prefix')
    assert all(5 in cap.saved[name] for name in cap.names)
    cap.finish()


def test_deferred_capture_waits_for_late_callbacks_at_finish(tmp_path):
    world = World()
    cap = ControlledCameraCapture(world, object(), fake_carla(), tmp_path / 'recording',
                                  camera_configs=default_camera_configs())
    cap.observe(SimpleNamespace(frame=5, timestamp=SimpleNamespace(elapsed_seconds=.25)), 'prefix',
                wait_for_frame=False)
    world.emit(5)
    cap.wait_received(5)
    result = cap.finish()
    assert result['frames'][0]['frame'] == 5


def test_custom_rig_records_its_own_names_and_dimensions(tmp_path):
    world = World()
    spec = default_camera_configs()['front']
    spec['width'], spec['height'], spec['sensor_tick'] = 1600, 900, 0.0
    cap = ControlledCameraCapture(world, object(), fake_carla(), tmp_path / 'recording',
                                  camera_configs={'CAM_FRONT': spec})
    world.emit(5)
    cap.observe(SimpleNamespace(frame=5, timestamp=SimpleNamespace(elapsed_seconds=.25)), 'prefix')
    manifest = cap.finish()
    assert manifest['width'] == 1600 and manifest['height'] == 900
    assert list(manifest['frames'][0]['images']) == ['CAM_FRONT']
    assert manifest['camera_configurations']['CAM_FRONT']['sensor_tick'] == 0.0
