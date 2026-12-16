"""Capture portable vehicle slots; diagnostic only, never a full checkpoint.

Saving overwrites each vehicle's in-server checkpoint slot. Run only on an
explicitly opted-in, synchronous tick owner with exclusive checkpoint-slot use.
"""
import base64
import hashlib
import json
import math
import re
import subprocess


def _zero_origin(value):
    return isinstance(value, list) and len(value) == 3 and all(type(v) is int and v == 0 for v in value)


def make_origin_probe(agent, traffic_manager_port, executable):
    """Use the evaluator-selected CARLA endpoint, not the requested port."""
    from .pdm_worker_client import diagnostic_worker_ports
    port, _ = diagnostic_worker_ports(agent, traffic_manager_port)
    endpoint = {'host': '127.0.0.1', 'port': port}
    def probe():
        return json.loads(subprocess.check_output([str(executable), str(port)], text=True))
    return endpoint, probe


def capture_vehicle_sample(world, build_id, *, max_vehicles=128, max_bytes=8 * 1024 * 1024,
                           origin_probe=None, allow_partial=False):
    if (not isinstance(build_id, str) or not re.fullmatch(r'[0-9a-f]{64}', build_id) or
            type(max_vehicles) is not int or max_vehicles < 1 or
            type(max_bytes) is not int or max_bytes < 1 or type(allow_partial) is not bool):
        raise ValueError('invalid vehicle sample identity or bounds')
    settings = world.get_settings()
    delta = settings.fixed_delta_seconds
    if (settings.synchronous_mode is not True or type(delta) not in (int, float) or
            not math.isfinite(delta) or delta <= 0):
        raise ValueError('vehicle sampling requires a synchronous fixed-step world')
    before = world.get_snapshot()
    if origin_probe is not None and not callable(origin_probe):
        raise ValueError('origin probe must be callable')
    origin = origin_probe() if origin_probe is not None else None
    if origin is not None and (not isinstance(origin, list) or len(origin) != 3 or
                               any(type(v) is not int for v in origin)):
        raise ValueError('invalid world origin observation')
    actors = sorted(world.get_actors().filter('vehicle.*'), key=lambda actor: actor.id)
    if (not actors or len(actors) > max_vehicles or len({a.id for a in actors}) != len(actors) or
            any(type(a.id) is not int or a.id < 1 for a in actors)):
        raise ValueError('vehicle sample is empty, oversized or has duplicate IDs')
    entries, failures, size = [], [], 0
    for actor in actors:
        try:
            if not actor.is_alive or before.find(actor.id) is None:
                raise ValueError('vehicle is absent from the source snapshot')
            if actor.save_physics_checkpoint() is not True:
                raise ValueError('vehicle checkpoint save rejected')
            payload = actor.export_physics_checkpoint(build_id)
            if not isinstance(payload, bytes) or not payload:
                raise ValueError('invalid portable vehicle checkpoint')
        except Exception as exc:
            if not allow_partial:
                raise ValueError('vehicle {} capture failed: {}'.format(actor.id, exc)) from exc
            state = {}
            for name in ('is_alive', 'is_active', 'is_dormant'):
                try:
                    value = getattr(actor, name)
                    state[name] = value if type(value) is bool else None
                except Exception:
                    state[name] = None
            failures.append({'actor_id': actor.id, 'type_id': actor.type_id,
                             'error': '{}: {}'.format(type(exc).__name__, str(exc)[:300]), 'actor_state': state})
            continue
        size += len(payload)
        if size > max_bytes:
            raise ValueError('vehicle checkpoint byte budget exceeded')
        entries.append({'actor_id': actor.id, 'type_id': actor.type_id, 'bytes': len(payload),
                        'sha256': hashlib.sha256(payload).hexdigest(),
                        'data_base64': base64.b64encode(payload).decode('ascii')})
    after = world.get_snapshot()
    if before.frame != after.frame:
        raise ValueError('world advanced during vehicle checkpoint capture')
    if origin_probe is not None and origin_probe() != origin:
        raise ValueError('world origin changed during vehicle checkpoint capture')
    current_ids = sorted(actor.id for actor in world.get_actors().filter('vehicle.*'))
    if current_ids != [actor.id for actor in actors]:
        raise ValueError('vehicle set changed during capture')
    if world.get_snapshot().frame != before.frame:
        raise ValueError('world advanced before vehicle sample completed')
    return {'schema': 'feedback-diagnostic-vehicle-checkpoints-v1', 'frame': before.frame,
            'build_id': build_id, 'fixed_delta_seconds': float(delta), 'vehicles': entries,
            'vehicle_count': len(actors), 'failures': failures, 'complete': not failures,
            'world_origin': origin, 'training_ready': False,
            'scope': 'portable vehicle physics slots only; not a simulator or scenario checkpoint',
            'limitations': ['slots are overwritten by capture', 'no walker, traffic manager or scenario state',
                            'same-frame checks do not prove an atomic multi-actor snapshot',
                            'world origin is unverified when omitted',
                            'build identity covers only the caller-selected files']}


def restore_vehicle_sample(world, sample, actor_mapping, build_id, *, origin_probe):
    """Import into mapped disposable actors; discard the world on any error."""
    if (not isinstance(sample, dict) or sample.get('schema') != 'feedback-diagnostic-vehicle-checkpoints-v1' or
            sample.get('training_ready') is not False or sample.get('complete') is not True or
            sample.get('failures') != [] or sample.get('build_id') != build_id or
            not isinstance(build_id, str) or re.fullmatch(r'[0-9a-f]{64}', build_id) is None or
            type(sample.get('frame')) is not int or sample['frame'] < 0 or
            not _zero_origin(sample.get('world_origin')) or not callable(origin_probe)):
        raise ValueError('vehicle sample identity or source origin is not verified')
    settings = world.get_settings()
    delta = settings.fixed_delta_seconds
    if (settings.synchronous_mode is not True or type(delta) not in (int, float) or
            not math.isfinite(delta) or delta <= 0 or type(sample.get('fixed_delta_seconds')) not in (int, float) or
            not math.isfinite(sample['fixed_delta_seconds']) or abs(delta - sample['fixed_delta_seconds']) > 1e-8 or
            not _zero_origin(origin_probe())):
        raise ValueError('target world settings or origin unsupported')
    before = world.get_snapshot()
    rows = sample.get('vehicles')
    if (not isinstance(rows, list) or not rows or len(rows) > 128 or
            sample.get('vehicle_count') != len(rows) or not isinstance(actor_mapping, dict)):
        raise ValueError('invalid vehicle mapping or sample')
    prepared, source_ids, target_ids, total = [], set(), set(), 0
    for row in rows:
        try:
            ident = row['actor_id']
            if type(ident) is not int or ident < 1 or ident in source_ids:
                raise ValueError('invalid or duplicate source vehicle')
            actor = actor_mapping[ident]
            payload = base64.b64decode(row['data_base64'], validate=True)
            if (not payload or len(payload) != row['bytes'] or hashlib.sha256(payload).hexdigest() != row['sha256'] or
                    not actor.is_alive or actor.type_id != row['type_id'] or type(actor.id) is not int or
                    actor.id < 1 or actor.id in target_ids or
                    before.find(actor.id) is None):
                raise ValueError('vehicle payload or target actor mismatch')
        except (KeyError, TypeError, AttributeError) as exc:
            raise ValueError('invalid vehicle sample row or actor mapping') from exc
        source_ids.add(ident)
        target_ids.add(actor.id)
        total += len(payload)
        if total > 8 * 1024 * 1024:
            raise ValueError('vehicle checkpoint byte budget exceeded')
        prepared.append((ident, actor, payload))
    try:
        for ident, actor, payload in prepared:
            if not actor.import_physics_checkpoint(payload, build_id, True) or not actor.restore_physics_checkpoint():
                raise RuntimeError('vehicle import or restore rejected: {}'.format(ident))
        if (world.get_snapshot().frame != before.frame or not _zero_origin(origin_probe()) or
                world.get_snapshot().frame != before.frame):
            raise RuntimeError('target frame or origin changed during restore')
    except Exception as exc:
        raise RuntimeError('partial vehicle restore failed; discard the disposable world') from exc
    return {'training_ready': False, 'source_frame': sample['frame'], 'target_frame': before.frame,
            'actor_mapping': {str(ident): actor.id for ident, actor, _ in prepared},
            'scope': 'portable vehicle physics only; no whole-scene acceptance'}
