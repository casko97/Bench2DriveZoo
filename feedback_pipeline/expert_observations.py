"""Persist a synchronized expert observation sequence as lossless artifacts.

A sequence is an experimental observation bundle, not a training dataset.
"""
import json
import math

from feedback_pipeline.navigation_checkpoint_replay import TOLERANCES


def save_expert_observations(store, camera_frames, timeline):
    import cv2
    import numpy as np

    if not isinstance(camera_frames, dict) or not camera_frames or not timeline:
        raise ValueError('camera frames and timeline must be nonempty')
    if any(not isinstance(name, str) or not name.startswith('CAM_') for name in camera_frames):
        raise ValueError('invalid camera names')
    if any(len(images) != len(timeline) for images in camera_frames.values()):
        raise ValueError('camera and timeline lengths differ')
    for index, row in enumerate(timeline):
        if (not isinstance(row, dict) or row.get('offset') != index or
                type(row.get('replay_frame')) is not int or
                type(row.get('source_frame')) is not int):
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
        if index == 0 and control is not None or index and not isinstance(control, dict):
            raise ValueError('invalid control alignment')
        if index and (row['replay_frame'] != timeline[index - 1]['replay_frame'] + 1 or
                      row['source_frame'] != timeline[index - 1]['source_frame'] + 1 or
                      row['simulation_time_seconds'] <= timeline[index - 1]['simulation_time_seconds']):
            raise ValueError('observation timeline must be consecutive')
    json.dumps(timeline, allow_nan=False)
    dimensions = {}
    for name, images in camera_frames.items():
        shape = images[0].shape
        if (len(shape) != 3 or not shape[0] or not shape[1] or shape[2] != 3 or images[0].dtype != np.uint8 or
                any(image.shape != shape or image.dtype != np.uint8 for image in images)):
            raise ValueError('camera images must have consistent uint8 BGR dimensions')
        dimensions[name] = {'height': shape[0], 'width': shape[1], 'channels': 'BGR'}
    artifacts, rows = {}, []
    for index, row in enumerate(timeline):
        refs = {}
        for name, images in camera_frames.items():
            ok, encoded = cv2.imencode('.png', images[index])
            if not ok:
                raise RuntimeError('camera image encoding failed')
            key = 'observation/{}/{:06d}'.format(name, index)
            artifacts[key] = store.put_artifact(encoded.tobytes(), 'image/png')
            refs[name] = key
        rows.append({**row, 'camera_artifacts': refs})
    manifest = {'schema': 'expert-observations-v1', 'training_ready': False,
                'encoding': 'lossless PNG; decoded as BGR', 'camera_order': list(camera_frames),
                'camera_dimensions': dimensions, 'frames': rows,
                'alignment': 'control_applied is the command applied to produce this observation; null at anchor',
                'limitations': ['controlled experiment only', 'not a Bench2Drive training dataset']}
    payload = json.dumps(manifest, allow_nan=False, sort_keys=True).encode('utf-8')
    artifacts['observation_manifest'] = store.put_artifact(payload, 'application/json')
    return artifacts, manifest
