"""Verify camera pixels against trace hashes and measure spatial differences."""
import hashlib

import numpy as np


def compare_camera_pixels(images, source, target, mean_limit, tile_limit):
    if not isinstance(images, (tuple, list)) or len(images) != 2:
        raise ValueError('each camera needs a source and target image')
    for image, observation in zip(images, (source, target)):
        if (not isinstance(image, np.ndarray) or image.dtype != np.uint8 or
                image.ndim != 3 or image.shape[2] not in (3, 4) or
                list(image.shape) != observation.get('shape') or
                str(image.dtype) != observation.get('dtype') or
                hashlib.sha256(image.tobytes()).hexdigest() != observation.get('sha256')):
            raise ValueError('camera pixels do not match trace observation')
    a, b = images
    difference = np.abs(a[:, :, :3].astype(np.int16) - b[:, :, :3].astype(np.int16))
    # Report the worst of an 8x8 grid as well as the whole-image mean: a
    # localized change should not disappear in a large uniform background.
    tiles = [tile for row in np.array_split(difference, min(8, a.shape[0]), axis=0)
             for tile in np.array_split(row, min(8, a.shape[1]), axis=1)]
    mean = float(difference.mean())
    worst_tile = max(float(tile.mean()) for tile in tiles)
    return {'mean_absolute_bgr': mean, 'maximum_tile_mean_absolute_bgr': worst_tile,
            'fraction_pixels_differing': float(np.any(difference != 0, axis=2).mean()),
            'maximum_channel_difference': int(difference.max()), 'tile_grid_max': [8, 8],
            'mean_limit': mean_limit, 'tile_mean_limit': tile_limit,
            'within_limits': mean <= mean_limit and worst_tile <= tile_limit}
