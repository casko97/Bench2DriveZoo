"""Capture one diagnostic replay input frame without writing training records."""
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path

CAMERAS = ('CAM_FRONT', 'CAM_FRONT_LEFT', 'CAM_FRONT_RIGHT', 'CAM_BACK', 'CAM_BACK_LEFT', 'CAM_BACK_RIGHT', 'bev')


class ReplayCandidateImages:
    def __init__(self, output_dir, source_frame):
        if type(source_frame) is not int or source_frame < 0:
            raise ValueError('source frame must be a non-negative integer')
        self.path, self.source_frame = Path(output_dir), source_frame
        self.executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix='replay-candidate-images')
        self.future = None

    def capture(self, source_frame, target_frame, input_data):
        if source_frame != self.source_frame:
            return False
        if self.future is not None:
            raise RuntimeError('candidate images already captured')
        images = {}
        for name in CAMERAS:
            if name not in input_data:
                raise ValueError('missing candidate camera {}'.format(name))
            frame, image = input_data[name]
            if frame != target_frame:
                raise ValueError('candidate camera {} is unsynchronized'.format(name))
            images[name] = image.copy()
        lidar = None
        if 'LIDAR_TOP' in input_data:
            from .lidar_capture import validate_lidar_points
            frame, points = input_data['LIDAR_TOP']
            if frame != target_frame:
                raise ValueError('candidate LiDAR is unsynchronized')
            lidar = validate_lidar_points(points).copy()
        self.future = self.executor.submit(self._write, target_frame, images, lidar)
        return True

    def _write(self, target_frame, images, lidar):
        import cv2
        self.path.mkdir(parents=True, exist_ok=False)
        result = {'schema': 'feedback-replay-candidate-images-v1', 'source_frame': self.source_frame,
                  'target_frame': target_frame, 'cameras': {},
                  'scope': 'diagnostic recorded-control replay inputs; not a training window'}
        for name, image in images.items():
            ok, encoded = cv2.imencode('.png', image)
            if not ok:
                raise RuntimeError('PNG encoding failed for {}'.format(name))
            raw, data = image.tobytes(), encoded.tobytes()
            filename = name + '.png'
            (self.path / filename).write_bytes(data)
            result['cameras'][name] = {'file': filename, 'shape': list(image.shape), 'dtype': str(image.dtype),
                'raw_sha256': hashlib.sha256(raw).hexdigest(), 'png_sha256': hashlib.sha256(data).hexdigest()}
        if lidar is not None:
            from .lidar_capture import encode_lidar_points
            data = encode_lidar_points(lidar)
            (self.path / 'LIDAR_TOP.npy').write_bytes(data)
            result['lidar'] = {'file': 'LIDAR_TOP.npy', 'sensor_frame': target_frame,
                'shape': list(lidar.shape), 'dtype': str(lidar.dtype),
                'raw_sha256': hashlib.sha256(lidar.tobytes()).hexdigest(),
                'npy_sha256': hashlib.sha256(data).hexdigest()}
        with (self.path / 'manifest.json').open('x', encoding='utf-8') as stream:
            json.dump(result, stream, sort_keys=True, allow_nan=False, indent=2)
            stream.write('\n')
        return result

    def close(self):
        try:
            if self.future is None:
                raise RuntimeError('requested candidate image frame was not reached')
            return self.future.result()
        finally:
            self.executor.shutdown(wait=True)
