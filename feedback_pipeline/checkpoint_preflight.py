"""Persist a CARLA capability report without enabling checkpoint capture."""
import hashlib
import importlib.util
import json
from pathlib import Path


SCHEMA = 'carla-reactive-checkpoint-preflight-v1'


class CheckpointPreflightError(RuntimeError):
    pass


def _load_backend(path):
    path = Path(path).resolve(strict=True)
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    spec = importlib.util.spec_from_file_location('_feedback_carla_checkpoint_capability', str(path))
    if spec is None or spec.loader is None:
        raise ValueError('could not load CARLA capability module')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
        raise ValueError('CARLA capability module changed during import')
    if not callable(getattr(module, 'inspect_checkpoint_capability', None)):
        raise ValueError('CARLA capability interface is missing')
    return module, {'path': str(path), 'sha256': digest}


def inspect_backend(module, world):
    report = module.inspect_checkpoint_capability(world)
    if not isinstance(report, dict) or report.get('schema') != SCHEMA:
        raise ValueError('unexpected CARLA capability report schema')
    if report.get('status') not in ('unsupported', 'unknown', 'inconsistent'):
        raise ValueError('unexpected CARLA capability report status')
    if type(report.get('start_frame')) is not int or type(report.get('end_frame')) is not int:
        raise ValueError('capability report is missing frame bounds')
    same_frame = report['start_frame'] == report['end_frame']
    if type(report.get('same_frame')) is not bool or report['same_frame'] != same_frame:
        raise ValueError('capability report frame consistency is invalid')
    if (report['status'] == 'inconsistent') == same_frame:
        raise ValueError('capability report status does not match frame bounds')
    for key, expected in (('actors', list), ('actor_counts', dict),
                          ('unsupported_reasons', list), ('unknown_conditions', list)):
        if not isinstance(report.get(key), expected):
            raise ValueError('capability report is missing {}'.format(key))
    json.dumps(report, allow_nan=False)
    return report


def record_preflight(world, *, backend_path, output_dir, route_index, repetition, scenario):
    """Write one report; failed inspection is recorded and then raises.

    A successful diagnostic never grants permission to capture a checkpoint.
    """
    if type(route_index) is not int or route_index < 0 or type(repetition) is not int or repetition < 0:
        raise ValueError('route index and repetition must be non-negative integers')
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    path = output_dir / 'route-{}-rep-{}.json'.format(route_index, repetition)
    envelope = {'schema': 'feedback-checkpoint-preflight-v1', 'route_index': route_index,
                'repetition': repetition, 'scenario': scenario,
                'stage': 'after_sensor_setup', 'checkpoint_capture_allowed': False,
                'capture_block_reason': 'Bench2Drive checkpoint capture is not implemented',
                'backend': None, 'report': None, 'error': None}
    error = None
    try:
        module, envelope['backend'] = _load_backend(backend_path)
        report = inspect_backend(module, world)
        envelope['report'] = report
    except Exception as exc:
        error = exc
        envelope['error'] = '{}: {}'.format(type(exc).__name__, exc)
    text = json.dumps(envelope, indent=2, allow_nan=False) + '\n'
    with path.open('x', encoding='utf-8') as stream:
        stream.write(text)
    if error is not None:
        raise CheckpointPreflightError('CARLA checkpoint preflight failed; report saved to {}'.format(path)) from error
    return {'path': str(path.resolve()), 'sha256': hashlib.sha256(text.encode('utf-8')).hexdigest(),
            'status': report['status'], 'checkpoint_capture_allowed': False}
