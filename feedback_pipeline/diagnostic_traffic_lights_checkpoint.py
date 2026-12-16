"""Capture CARLA's portable traffic-light state, not a simulator checkpoint."""
import base64
import hashlib
import math
from pathlib import Path
import re
import subprocess
import tempfile

MAX_BYTES = 8 * 1024 * 1024
SCHEMA = 'feedback-diagnostic-traffic-lights-checkpoint-v1'


def _settings(world, build_id, port):
    if (not isinstance(build_id, str) or re.fullmatch(r'[0-9a-f]{64}', build_id) is None or
            type(port) is not int or not 1 <= port <= 65535):
        raise ValueError('invalid traffic-light checkpoint identity or port')
    settings = world.get_settings()
    delta = settings.fixed_delta_seconds
    if (settings.synchronous_mode is not True or type(delta) not in (int, float) or
            not math.isfinite(delta) or delta <= 0):
        raise ValueError('traffic-light checkpoint requires a synchronous fixed-step world')
    return float(delta)


def capture_traffic_lights_sample(world, build_id, port, helper):
    delta = _settings(world, build_id, port)
    frame = world.get_snapshot().frame
    if type(frame) is not int or frame < 0:
        raise ValueError('invalid source frame')
    with tempfile.TemporaryDirectory(prefix='feedback-light-checkpoint-') as tmp:
        path = Path(tmp) / 'lights.msgpack'
        subprocess.run([str(helper), str(port), 'export', str(path), build_id], check=True, timeout=40)
        size = path.stat().st_size
        if not 0 < size <= MAX_BYTES:
            raise ValueError('traffic-light checkpoint exceeds size bounds')
        data = path.read_bytes()
    if len(data) != size or world.get_snapshot().frame != frame:
        raise ValueError('world advanced or payload changed during traffic-light capture')
    return {'schema': SCHEMA, 'frame': frame, 'build_id': build_id, 'fixed_delta_seconds': delta,
            'bytes': size, 'sha256': hashlib.sha256(data).hexdigest(),
            'data_base64': base64.b64encode(data).decode('ascii'), 'training_ready': False,
            'scope': 'portable traffic-light controllers only; not a simulator checkpoint'}


def restore_traffic_lights_sample(world, sample, build_id, port, helper):
    delta = _settings(world, build_id, port)
    if (not isinstance(sample, dict) or sample.get('schema') != SCHEMA or
            sample.get('training_ready') is not False or sample.get('build_id') != build_id or
            type(sample.get('frame')) is not int or sample['frame'] < 0 or
            type(sample.get('fixed_delta_seconds')) not in (int, float) or
            not math.isfinite(sample['fixed_delta_seconds']) or abs(sample['fixed_delta_seconds'] - delta) > 1e-8):
        raise ValueError('traffic-light checkpoint identity or timestep mismatch')
    try:
        if not isinstance(sample.get('data_base64'), str) or len(sample['data_base64']) > 4 * ((MAX_BYTES + 2) // 3):
            raise ValueError('traffic-light checkpoint payload exceeds size bounds')
        data = base64.b64decode(sample['data_base64'], validate=True)
        if (not 0 < len(data) <= MAX_BYTES or sample.get('bytes') != len(data) or
                sample.get('sha256') != hashlib.sha256(data).hexdigest()):
            raise ValueError('traffic-light checkpoint payload mismatch')
    except (KeyError, TypeError) as exc:
        raise ValueError('invalid traffic-light checkpoint payload') from exc
    frame = world.get_snapshot().frame
    try:
        with tempfile.TemporaryDirectory(prefix='feedback-light-restore-') as tmp:
            path = Path(tmp) / 'lights.msgpack'
            path.write_bytes(data)
            subprocess.run([str(helper), str(port), 'import', str(path), build_id], check=True, timeout=40)
        if world.get_snapshot().frame != frame:
            raise RuntimeError('world advanced during traffic-light restore')
    except Exception as exc:
        raise RuntimeError('traffic-light restore failed; discard the disposable world') from exc
    return {'source_frame': sample['frame'], 'target_frame': frame, 'training_ready': False,
            'scope': 'portable traffic-light controllers only; no whole-scene acceptance'}
