from types import SimpleNamespace
import json
import pytest
from feedback_pipeline.controlled_camera_capture import ControlledCameraCapture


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
