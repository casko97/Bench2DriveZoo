"""Persist synchronized expert observations as lossless artifacts.

These experimental bundles are not Bench2Drive training datasets.
"""
import json
import math

from feedback_pipeline.navigation_checkpoint_replay import TOLERANCES


class ExpertObservationWriter:
    """Encode one synchronized frame at a time; retain only metadata and blob refs."""

    def __init__(self, store, camera_names, max_frames):
        if (not isinstance(camera_names, (tuple, list)) or not camera_names or
                len(set(camera_names)) != len(camera_names) or
                any(not isinstance(name, str) or not name.startswith('CAM_') for name in camera_names)):
            raise ValueError('unique camera names are required')
        if type(max_frames) is not int or max_frames < 1:
            raise ValueError('max_frames must be positive')
        self.store = store
        self.camera_names = tuple(camera_names)
        self.max_frames = max_frames
        self.rows = []
        self.artifacts = {}
        self.dimensions = {}
        self.finished = False

    def append(self, row, images):
        import cv2
        import numpy as np

        index = len(self.rows)
        if self.finished or index >= self.max_frames:
            raise ValueError('observation writer is finished or frame limit reached')
        if (not isinstance(row, dict) or row.get('offset') != index or
                type(row.get('replay_frame')) is not int or type(row.get('source_frame')) is not int):
            raise ValueError('invalid observation frame')
        timestamp = row.get('simulation_time_seconds')
        if type(timestamp) not in (float, int) or not math.isfinite(timestamp):
            raise ValueError('invalid observation timestamp')
        nav = row.get('navigation')
        if not isinstance(nav, dict) or set(nav) != set(TOLERANCES):
            raise ValueError('missing navigation observations')
        for name, limits in TOLERANCES.items():
            samples = nav[name]
            if (not isinstance(samples, list) or len(samples) != len(limits) or
                    any(type(value) not in (float, int) or not math.isfinite(value) for value in samples)):
                raise ValueError('invalid navigation observation')
        if not isinstance(row.get('state'), dict):
            raise ValueError('missing observed state')
        control = row.get('control_applied')
        if (index == 0 and control is not None) or (index and not isinstance(control, dict)):
            raise ValueError('invalid control alignment')
        if index and (row['replay_frame'] != self.rows[-1]['replay_frame'] + 1 or
                      row['source_frame'] != self.rows[-1]['source_frame'] + 1 or
                      timestamp <= self.rows[-1]['simulation_time_seconds']):
            raise ValueError('observation timeline must be consecutive')
        json.dumps(row, allow_nan=False)
        if not isinstance(images, dict) or set(images) != set(self.camera_names):
            raise ValueError('camera images differ from declared camera names')
        for name in self.camera_names:
            image = images[name]
            if (not isinstance(image, np.ndarray) or image.ndim != 3 or not image.shape[0] or not image.shape[1] or
                    image.shape[2] != 3 or image.dtype != np.uint8):
                raise ValueError('camera images must have consistent uint8 BGR dimensions')
            dims = {'height': image.shape[0], 'width': image.shape[1], 'channels': 'BGR'}
            if name in self.dimensions and dims != self.dimensions[name]:
                raise ValueError('camera images must have consistent uint8 BGR dimensions')
        refs = {}
        for name in self.camera_names:
            image = images[name]
            ok, encoded = cv2.imencode('.png', image)
            if not ok:
                raise RuntimeError('camera image encoding failed')
            key = 'observation/{}/{:06d}'.format(name, index)
            self.artifacts[key] = self.store.put_artifact(encoded.tobytes(), 'image/png')
            self.dimensions[name] = {'height': image.shape[0], 'width': image.shape[1], 'channels': 'BGR'}
            refs[name] = key
        # Copy nested metadata so later mutations by the simulator cannot change prior frames.
        self.rows.append({**json.loads(json.dumps(row, allow_nan=False)), 'camera_artifacts': refs})

    def finish(self):
        if self.finished or not self.rows:
            raise ValueError('observation writer is finished or empty')
        manifest = {'schema': 'expert-observations-v1', 'training_ready': False,
                    'encoding': 'lossless PNG; decoded as BGR', 'camera_order': list(self.camera_names),
                    'camera_dimensions': self.dimensions, 'frames': self.rows,
                    'alignment': 'control_applied is the command applied to produce this observation; null at anchor',
                    'limitations': ['controlled experiment only', 'not a Bench2Drive training dataset']}
        payload = json.dumps(manifest, allow_nan=False, sort_keys=True).encode('utf-8')
        self.artifacts['observation_manifest'] = self.store.put_artifact(payload, 'application/json')
        self.finished = True
        return self.artifacts, manifest


def save_expert_observations(store, camera_frames, timeline):
    if not isinstance(camera_frames, dict) or not camera_frames or not timeline:
        raise ValueError('camera frames and timeline must be nonempty')
    if any(len(images) != len(timeline) for images in camera_frames.values()):
        raise ValueError('camera and timeline lengths differ')
    writer = ExpertObservationWriter(store, list(camera_frames), len(timeline))
    for index, row in enumerate(timeline):
        writer.append(row, {name: frames[index] for name, frames in camera_frames.items()})
    return writer.finish()
