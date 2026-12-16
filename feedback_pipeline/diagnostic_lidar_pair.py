"""Verify paired diagnostic LiDAR artifacts against their observation traces."""
import hashlib
from pathlib import Path

from .lidar_capture import decode_lidar_points


def _sha(data):
    return hashlib.sha256(data).hexdigest()


def _verify(data, observation, frame):
    points = decode_lidar_points(data)
    if (observation.get('frame') != frame or observation.get('sha256') != _sha(points.tobytes()) or
            observation.get('shape') != list(points.shape) or observation.get('dtype') != str(points.dtype)):
        raise ValueError('LiDAR differs from observation trace')
    return points


def verify_lidar_pair(root, capture, source_frame, target_frame, source_ref, item, source_obs, target_obs):
    digest = source_ref.get('digest')
    if (not isinstance(digest, str) or len(digest) != 64 or
            any(c not in '0123456789abcdef' for c in digest)):
        raise ValueError('invalid source LiDAR digest')
    source_path = Path(root) / 'blobs' / digest
    source_data = source_path.read_bytes()
    if _sha(source_data) != digest or len(source_data) != source_ref.get('size'):
        raise ValueError('source LiDAR artifact integrity failure')
    source = _verify(source_data, source_obs, source_frame)
    filename = '{:08d}_LIDAR_TOP.npy'.format(source_frame)
    if item.get('file') != filename or item.get('sensor_frame') != target_frame:
        raise ValueError('target LiDAR filename or frame differs')
    target_path = Path(capture) / filename
    target_data = target_path.read_bytes()
    if _sha(target_data) != item.get('npy_sha256'):
        raise ValueError('target LiDAR artifact integrity failure')
    target = _verify(target_data, target_obs, target_frame)
    if (item.get('raw_sha256') != _sha(target.tobytes()) or item.get('shape') != list(target.shape) or
            item.get('dtype') != str(target.dtype)):
        raise ValueError('target LiDAR manifest differs')
    return ({'path': str(source_path.resolve()), 'sha256': digest, 'encoding': 'npy', 'points': len(source)},
            {'path': str(target_path.resolve()), 'sha256': item['npy_sha256'],
             'encoding': 'npy', 'points': len(target)})
