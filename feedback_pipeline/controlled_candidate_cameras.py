"""Collect one frame from a source-configured camera rig in a controlled probe."""
import hashlib
import json
from pathlib import Path
import threading

from .benchmark_common_start import CAMERAS


class ControlledCandidateCameras:
    def __init__(self, world, carla, ego, specs, target_frame, on_image=None):
        if type(target_frame) is not int or target_frame < 0:
            raise ValueError('invalid target camera frame')
        cameras = [x for x in specs if x.get('id') in CAMERAS]
        if len(cameras) != len(CAMERAS) or {x.get('id') for x in cameras} != set(CAMERAS):
            raise ValueError('camera configuration is incomplete or ambiguous')
        self.carla, self.target_frame = carla, target_frame
        self.lock, self.ready, self.images, self.sensors = threading.Lock(), threading.Event(), {}, []
        try:
            for spec in cameras:
                if spec.get('type') != 'sensor.camera.rgb' or any(key not in spec for key in
                        ('x', 'y', 'z', 'pitch', 'yaw', 'roll', 'width', 'height', 'fov')):
                    raise ValueError('unsupported camera specification')
                bp = world.get_blueprint_library().find('sensor.camera.rgb')
                for key, value in (('image_size_x', spec['width']), ('image_size_y', spec['height']), ('fov', spec['fov'])):
                    bp.set_attribute(key, str(value))
                pose = carla.Transform(carla.Location(x=spec['x'], y=spec['y'], z=spec['z']),
                    carla.Rotation(pitch=spec['pitch'], yaw=spec['yaw'], roll=spec['roll']))
                sensor = world.spawn_actor(bp, pose, attach_to=ego)
                self.sensors.append(sensor)
                name = spec['id']
                def callback(image, name=name):
                    if on_image is not None:
                        on_image(name, image)
                    if image.frame != self.target_frame:
                        return
                    with self.lock:
                        if name not in self.images:
                            self.images[name] = {'frame': image.frame, 'width': image.width, 'height': image.height,
                                                 'raw': bytes(image.raw_data)}
                        if len(self.images) == len(CAMERAS):
                            self.ready.set()
                sensor.listen(callback)
        except BaseException:
            self.close()
            raise

    def save(self, output, timeout=30.):
        import cv2
        import numpy as np
        if not self.ready.wait(timeout):
            raise TimeoutError('candidate camera images missing: {}'.format(sorted(set(CAMERAS) - set(self.images))))
        path = Path(output)
        path.mkdir(parents=True, exist_ok=False)
        result = {'schema': 'controlled-candidate-cameras-v1', 'target_frame': self.target_frame,
                  'training_ready': False, 'cameras': {},
                  'scope': 'one controlled candidate frame; not an accepted model input'}
        with self.lock:
            for name in CAMERAS:
                item = self.images[name]
                array = np.frombuffer(item['raw'], dtype=np.uint8).reshape((item['height'], item['width'], 4))
                ok, encoded = cv2.imencode('.png', array)
                if not ok:
                    raise RuntimeError('failed to encode camera {}'.format(name))
                data = encoded.tobytes()
                (path / (name + '.png')).write_bytes(data)
                result['cameras'][name] = {'file': name + '.png', 'shape': list(array.shape), 'dtype': str(array.dtype),
                    'raw_sha256': hashlib.sha256(item['raw']).hexdigest(), 'png_sha256': hashlib.sha256(data).hexdigest()}
        with (path / 'manifest.json').open('x') as out:
            json.dump(result, out, indent=2, allow_nan=False)
            out.write('\n')
        return result

    def close(self):
        for sensor in self.sensors:
            sensor.stop()
            sensor.destroy()
        self.sensors = []
