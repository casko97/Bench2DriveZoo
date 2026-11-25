"""Validate synchronized camera history around a controlled checkpoint."""
from .camera_checkpoint_replay import load_camera_window


def load_multicamera_window(store, anchor_id, camera_names, history_count=10):
    import cv2
    import numpy as np

    if not camera_names or len(set(camera_names)) != len(camera_names) or history_count < 1:
        raise ValueError('unique camera names and positive history count are required')
    anchor, post, recipe, _, _, actions = load_camera_window(store, anchor_id, camera_names[0])
    if len(anchor.observation_history) < history_count:
        raise ValueError('insufficient pre-checkpoint observation history')
    history = [store.get(frame_id) for frame_id in anchor.observation_history[-history_count:]]
    frames = history + post
    if any(b.frame_number != a.frame_number + 1 for a, b in zip(frames, frames[1:])):
        raise ValueError('observation history must be contiguous with checkpoint')
    samples, images = [], {name: [] for name in camera_names}
    for frame in frames:
        if frame.status in ('failed', 'rejected') or not isinstance(frame.policy_context.get('applied_control'), dict):
            raise ValueError('observation history lacks a valid applied control')
        if 'sampled_simulation' not in frame.policy_context:
            raise ValueError('sampled simulation state is missing')
        samples.append(frame.policy_context['sampled_simulation'])
        for name in camera_names:
            if frame.metadata.get('sensor_frames', {}).get(name) != frame.frame_number:
                raise ValueError('{} frame missing or unsynchronized'.format(name))
            if name not in frame.artifacts:
                raise ValueError('{} artifact is missing'.format(name))
            pixels = cv2.imdecode(np.frombuffer(store.read_artifact(frame.artifacts[name]), dtype=np.uint8),
                                  cv2.IMREAD_COLOR)
            if pixels is None or pixels.shape != (360, 640, 3):
                raise ValueError('{} image is invalid'.format(name))
            images[name].append(pixels)
    return anchor, frames, recipe, images, samples, actions
