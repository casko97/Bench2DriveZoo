from types import SimpleNamespace
import json
import numpy as np
import pytest
from feedback_pipeline.benchmark_common_start import CAMERAS
from feedback_pipeline.controlled_candidate_cameras import ControlledCandidateCameras


def test_capture_matches_exact_frame_and_saves_all_camera_bytes(tmp_path):
    sensors = []
    class Sensor:
        def listen(self, callback): self.callback = callback
        def stop(self): pass
        def destroy(self): pass
    def spawn(*args, **kwargs):
        sensor = Sensor()
        sensors.append(sensor)
        return sensor
    bp = SimpleNamespace(set_attribute=lambda *args: None)
    world = SimpleNamespace(get_blueprint_library=lambda: SimpleNamespace(find=lambda _: bp), spawn_actor=spawn)
    carla = SimpleNamespace(Location=lambda **kwargs: kwargs, Rotation=lambda **kwargs: kwargs,
                            Transform=lambda location, rotation: (location, rotation))
    specs = [dict(id=name, type='sensor.camera.rgb', x=0, y=0, z=0, pitch=0, yaw=0, roll=0,
                  width=2, height=2, fov=70) for name in CAMERAS]
    capture = ControlledCandidateCameras(world, carla, object(), specs, 10)
    payload = np.zeros((2, 2, 4), dtype=np.uint8).tobytes()
    for sensor in sensors:
        sensor.callback(SimpleNamespace(frame=9, width=2, height=2, raw_data=payload))
    with pytest.raises(TimeoutError):
        capture.save(tmp_path / 'missing', timeout=.01)
    for sensor in sensors:
        sensor.callback(SimpleNamespace(frame=10, width=2, height=2, raw_data=payload))
    result = capture.save(tmp_path / 'capture', timeout=.1)
    assert set(result['cameras']) == set(CAMERAS) and not result['training_ready']
    assert json.loads((tmp_path / 'capture' / 'manifest.json').read_text())['target_frame'] == 10
    capture.close()
