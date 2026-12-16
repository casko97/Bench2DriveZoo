"""Read an existing VAD feedback window and recover its recorded route inputs.

This is an observation-only diagnostic; it does not restore CARLA or a policy's
hidden state. The original database is opened read-only.
"""
import hashlib
import json
import math
from pathlib import Path
import sqlite3

from .saved_images import is_jpeg

CAMERAS = ('CAM_FRONT', 'CAM_FRONT_LEFT', 'CAM_FRONT_RIGHT',
           'CAM_BACK', 'CAM_BACK_LEFT', 'CAM_BACK_RIGHT')


def _record(connection, identifier, expected):
    row = connection.execute('SELECT kind, payload FROM records WHERE id=?', (identifier,)).fetchone()
    if row is None or row[0] != expected:
        raise ValueError('missing {} {}'.format(expected, identifier))
    return json.loads(row[1])


def read_window(root, window_id):
    root = Path(root)
    connection = sqlite3.connect((root / 'feedback.sqlite3').resolve().as_uri() + '?mode=ro', uri=True)
    try:
        window = _record(connection, window_id, 'event_window')
        if window['status'] != 'complete':
            raise ValueError('the observation window must be complete')
        trigger = _record(connection, window['trigger_id'], 'trigger')
        run = _record(connection, trigger['run_id'], 'collection_run')
        training = _record(connection, run['round_id'], 'training_round')
        frames = [_record(connection, identifier, 'frame') for identifier in window['frame_ids']]
        if len(frames) < 2 or any(b['frame_number'] != a['frame_number'] + 1 for a, b in zip(frames, frames[1:])):
            raise ValueError('observation frames must be nonempty and contiguous')
        for frame in frames:
            if frame['run_id'] != run['id'] or frame['status'] in ('failed', 'rejected'):
                raise ValueError('frame is invalid or belongs to another run')
            context = frame['policy_context']
            nav = context.get('sensor_values', {})
            if any(name not in nav or nav[name].get('frame') != frame['frame_number'] for name in ('GPS', 'IMU', 'SPEED')):
                raise ValueError('navigation inputs are missing or unsynchronized')
            if any(name not in frame['artifacts'] or frame['metadata'].get('sensor_frames', {}).get(name) != frame['frame_number']
                   for name in CAMERAS):
                raise ValueError('camera inputs are missing or unsynchronized')
            output = context.get('planned_trajectories', {})
            # The validation stand-in has no VAD target point; see team_code/standin_b2d_agent.py.
            has_target = output.get('agent') == 'standin_not_vad' or (
                isinstance(output.get('target'), list) and len(output['target']) == 2)
            if (not has_target or not isinstance(output.get('command'), int) or not 0 <= output['command'] < 6 or
                    not isinstance(output.get('all_plan'), list) or len(output['all_plan']) != 6 or
                    not isinstance(context.get('previous_controls'), list)):
                raise ValueError('recorded policy context is incomplete')
        return {'window': window, 'trigger': trigger, 'run': run, 'training_round': training, 'frames': frames}
    finally:
        connection.close()


def read_image(root, artifact):
    import cv2
    import numpy as np
    digest = artifact['digest']
    if not isinstance(digest, str) or len(digest) != 64 or any(c not in '0123456789abcdef' for c in digest):
        raise ValueError('invalid camera artifact digest')
    data = (Path(root) / 'blobs' / digest).read_bytes()
    if len(data) != artifact['size'] or hashlib.sha256(data).hexdigest() != digest:
        raise ValueError('camera artifact integrity failure')
    image = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_UNCHANGED)
    if image is not None and is_jpeg(data):
        image = cv2.cvtColor(image, cv2.COLOR_BGR2BGRA)  # Close to the original, not equal.
    if image is None or image.shape != (900, 1600, 4) or image.dtype != np.uint8:
        raise ValueError('expected a 1600×900 camera image')
    return image


def route_node(position, compass, local_target):
    """Recover a planner node that yields the recorded local target exactly."""
    import numpy as np
    if len(position) != 2 or len(local_target) != 2 or not math.isfinite(float(compass)):
        raise ValueError('invalid recorded route target')
    cosine, sine = math.cos(compass), math.sin(compass)
    dx = cosine * local_target[0] + sine * local_target[1]
    dy = -sine * local_target[0] + cosine * local_target[1]
    return np.array([position[0] + dx, position[1] - dy])
