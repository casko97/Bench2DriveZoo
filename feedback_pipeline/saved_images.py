"""Camera images on disk: JPEG like the dataset, or lossless PNG for debugging.

JPEG cannot be decoded to the original pixels. Its record therefore keeps the
digest of the original image, which is compared with the simulator trace.
"""
import hashlib
import os

JPEG_QUALITY = 20  # Bench2Drive's own images; exported clips use the files unchanged.


def jpeg_requested(environment=os.environ):
    value = environment.get('FEEDBACK_LOSSLESS_IMAGES', '0')
    if value not in ('0', '1'):
        raise ValueError('FEEDBACK_LOSSLESS_IMAGES must be 0 or 1')
    return value == '0'


def is_jpeg(data):
    return data[:3] == b'\xff\xd8\xff'


def encode(image, jpeg):
    """Encode a BGR or BGRA image; JPEG drops the unused alpha channel."""
    import cv2
    import numpy as np
    ok, encoded = (cv2.imencode('.jpg', np.ascontiguousarray(image[:, :, :3]), [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
                   if jpeg else cv2.imencode('.png', image))
    if not ok:
        raise RuntimeError('image encoding failed')
    return encoded.tobytes()


def decode(data, recorded_digest=None):
    """Return the image and the digest of its original pixels.

    JPEG images are returned as BGRA, the simulator's format.
    """
    import cv2
    import numpy as np
    image = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_UNCHANGED)
    if image is None:
        raise ValueError('image cannot be decoded')
    if is_jpeg(data):
        if recorded_digest is None:
            raise ValueError('JPEG image without the digest of its original pixels')
        return cv2.cvtColor(image, cv2.COLOR_BGR2BGRA), recorded_digest
    return image, hashlib.sha256(image.tobytes()).hexdigest()


def captured(folder, item, stem):
    """Read one image of a DiagnosticMulticameraCapture and check it against its row."""
    kind = 'png' if 'png_sha256' in item else 'jpeg'
    if item['file'] != '{}.{}'.format(stem, {'png': 'png', 'jpeg': 'jpg'}[kind]):
        raise ValueError('invalid camera filename')
    data = (folder / item['file']).read_bytes()
    if hashlib.sha256(data).hexdigest() != item[kind + '_sha256'] or is_jpeg(data) != (kind == 'jpeg'):
        raise ValueError('camera file digest differs')
    image, digest = decode(data, item['raw_sha256'])
    if list(image.shape) != item['shape'] or str(image.dtype) != item['dtype'] or digest != item['raw_sha256']:
        raise ValueError('camera image differs from its record')
    return image, {'path': str((folder / item['file']).resolve()), 'sha256': item[kind + '_sha256'], 'encoding': kind}


def stored(frame_artifact, data, metadata, name):
    """Decode a recorded window image; ``metadata`` is that frame's metadata."""
    if hashlib.sha256(data).hexdigest() != frame_artifact:
        raise ValueError('camera artifact integrity failure')
    return decode(data, metadata.get('raw_sha256', {}).get(name))
