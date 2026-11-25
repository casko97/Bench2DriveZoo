"""Load a controlled camera checkpoint and its aligned feedback window."""
import json


def load_camera_window(store, anchor_id, camera_name='CAM_FRONT'):
    """Verify and load the complete post-checkpoint window and PNG artifacts."""
    import cv2
    import numpy as np

    anchor = store.get(anchor_id)
    if anchor.kind != 'anchor' or anchor.status != 'pending' or 'simulator_checkpoint' not in anchor.artifacts:
        raise ValueError('expected a pending anchor with a checkpoint')
    windows = [store.get(identifier) for identifier in store.list_ids('event_window')]
    windows = [window for window in windows if window.trigger_id == anchor.trigger_id]
    if len(windows) != 1 or windows[0].status != 'complete':
        raise ValueError('expected exactly one complete event window')
    anchor_frame = store.get(anchor.frame_id)
    frames = [store.get(identifier) for identifier in windows[0].frame_ids]
    frames = [frame for frame in frames if frame.frame_number >= anchor_frame.frame_number]
    if len(frames) < 2 or frames[0].id != anchor.frame_id or any(
            b.frame_number != a.frame_number + 1 for a, b in zip(frames, frames[1:])):
        raise ValueError('checkpoint and continuation frames must be contiguous')
    images, samples, actions = [], [], []
    for index, frame in enumerate(frames):
        if frame.status in ('failed', 'rejected'):
            raise ValueError('window contains a failed frame')
        if frame.metadata.get('sensor_frames', {}).get(camera_name) != frame.frame_number:
            raise ValueError('camera frame is missing or unsynchronized')
        if camera_name not in frame.artifacts:
            raise ValueError('camera artifact is missing')
        image = cv2.imdecode(np.frombuffer(store.read_artifact(frame.artifacts[camera_name]), dtype=np.uint8),
                             cv2.IMREAD_COLOR)
        if image is None or image.shape != (360, 640, 3):
            raise ValueError('invalid controlled camera image')
        images.append(image)
        if 'sampled_simulation' not in frame.policy_context:
            raise ValueError('sampled simulation state is missing')
        samples.append(frame.policy_context['sampled_simulation'])
        if index:
            action = frame.policy_context.get('applied_control')
            if not isinstance(action, dict):
                raise ValueError('applied control is missing')
            actions.append(action)
    recipe_bytes = store.read_artifact(anchor.artifacts['simulator_checkpoint'])
    recipe = json.loads(recipe_bytes)
    return anchor, frames, recipe, images, samples, actions
