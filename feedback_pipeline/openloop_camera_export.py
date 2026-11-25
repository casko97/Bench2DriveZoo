"""Export synchronized VAD cameras with the open-loop loader's BGR semantics.

This is an observation preview, not a Bench2Drive training-info generator.
"""
import hashlib
import json
from pathlib import Path

from feedback_pipeline.vad_observation_replay import CAMERAS, read_image, read_window


def export_camera_sample(feedback_data, window_id, frame_index, output):
    import cv2

    window = read_window(feedback_data, window_id)
    frames = window['frames']
    if not 0 <= frame_index < len(frames):
        raise ValueError('frame index is outside the window')
    frame = frames[frame_index]
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    manifest = {'kind': 'openloop_camera_observation_preview', 'training_ready': False,
                'window_id': window_id, 'frame_id': frame['id'],
                'frame_number': frame['frame_number'], 'camera_order': list(CAMERAS),
                'encoding': 'lossless PNG, decoded as BGR by the open-loop loader',
                'limitations': ['camera observations only; no dataset info records or training labels',
                                'PNG avoids introducing JPEG compression into recorded pixels'],
                'images': {}}
    for name in CAMERAS:
        bgra = read_image(feedback_data, frame['artifacts'][name])
        # CARLA records BGRA; cv2 writes BGR as PNG RGB and its loader reads BGR.
        bgr = bgra[:, :, :3].copy()
        ok, encoded = cv2.imencode('.png', bgr)
        if not ok:
            raise RuntimeError('failed to encode {}'.format(name))
        data = encoded.tobytes()
        filename = name + '.png'
        (output / filename).write_bytes(data)
        manifest['images'][name] = {'path': filename, 'sha256': hashlib.sha256(data).hexdigest(),
                                    'source_sha256': frame['artifacts'][name]['digest']}
    (output / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    return manifest
