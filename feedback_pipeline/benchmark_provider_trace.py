"""Opt-in, observation-only tracing of selected ScenarioRunner provider calls.

This does not intercept CARLA RPC responses or mutations outside these provider
methods. Trace calls may perturb scheduling and pool snapshots are not atomic.
"""
import functools
import inspect
import math
import threading


MAX_ITEMS = 64


def _scalar(value):
    if value is None or type(value) in (str, bool, int):
        return value
    if type(value) is float and math.isfinite(value):
        return value
    return {'unavailable_type': type(value).__name__}


def _mapping(value):
    if value is None:
        return None
    if not isinstance(value, dict):
        return {'unavailable_type': type(value).__name__}
    items = list(value.items())
    return {'items': [[_scalar(k), _scalar(v)] for k, v in items[:MAX_ITEMS]],
            'count': len(items), 'truncated': len(items) > MAX_ITEMS}


def _location(value):
    if value is None:
        return None
    return [_scalar(value.x), _scalar(value.y), _scalar(value.z)]


def _transform(value):
    if value is None:
        return None
    return {'location': _location(value.location),
            'rotation': [_scalar(value.rotation.pitch), _scalar(value.rotation.yaw), _scalar(value.rotation.roll)]}


def _limited(values, describe):
    if values is None:
        return None
    count = len(values)
    return {'items': [describe(item) for item in values[:MAX_ITEMS]], 'count': count, 'truncated': count > MAX_ITEMS}


def _configured_actor(actor):
    return {'model': _scalar(getattr(actor, 'model', None)), 'role': _scalar(getattr(actor, 'rolename', None)),
            'category': _scalar(getattr(actor, 'category', None)), 'color': _scalar(getattr(actor, 'color', None)),
            'autopilot': _scalar(getattr(actor, 'autopilot', None)),
            'random_location': _scalar(getattr(actor, 'random_location', None)),
            'transform': _transform(getattr(actor, 'transform', None)), 'args': _mapping(getattr(actor, 'args', None))}


def _command(command):
    return {'type': type(command).__name__, 'transform': _transform(getattr(command, 'transform', None))}


def _actor(actor):
    if actor is None:
        return None
    return {'id': _scalar(actor.id), 'type': _scalar(actor.type_id)}


def _request(method, arguments):
    if method == 'request_new_actors':
        return {'actors': _limited(arguments['actor_list'], _configured_actor),
                'attribute_filter': _mapping(arguments['attribute_filter']), 'tick': _scalar(arguments['tick'])}
    if method == 'request_new_batch_actors':
        return {'model': _scalar(arguments['model']), 'amount': _scalar(arguments['amount']),
                'spawn_points': _limited(arguments['spawn_points'], _transform),
                'autopilot': _scalar(arguments['autopilot']), 'random_location': _scalar(arguments['random_location']),
                'rolename': _scalar(arguments['rolename']), 'attribute_filter': _mapping(arguments['attribute_filter']),
                'tick': _scalar(arguments['tick'])}
    if method == 'handle_actor_batch':
        return {'commands': _limited(arguments['batch'], _command), 'tick': _scalar(arguments['tick'])}
    if method == 'remove_actor_by_id':
        return {'actor_id': _scalar(arguments['actor_id'])}
    if method == 'remove_actors_in_surrounding':
        return {'location': _location(arguments['location']), 'distance': _scalar(arguments['distance'])}
    raise ValueError('unsupported provider trace method')


class ProviderMutationTrace:
    """Log selected provider call boundaries without changing return/error behavior."""
    METHODS = ('request_new_actors', 'request_new_batch_actors', 'handle_actor_batch',
               'remove_actor_by_id', 'remove_actors_in_surrounding')

    def __init__(self, trace, context):
        self.trace, self.context = trace, context
        self.lock = threading.Lock()
        self.next_id = 0
        self.local = threading.local()

    def _emit(self, kind, **fields):
        try:
            self.trace.emit(kind, **fields)
        except Exception:
            # Instrumentation must not change the provider's behavior.
            pass

    def _context(self):
        try:
            value = self.context()
            if not isinstance(value, dict) or set(value) != {'frame', 'elapsed_seconds'}:
                raise ValueError('invalid trace context')
            return value
        except Exception as exc:
            self._emit('trace_error', operation='provider_context', error=str(exc))
            return {'frame': None, 'elapsed_seconds': None}

    def _pool(self, provider):
        try:
            values = sorted(provider._carla_actor_pool.keys())
            return {'ids': values[:MAX_ITEMS], 'count': len(values), 'truncated': len(values) > MAX_ITEMS}
        except Exception as exc:
            self._emit('trace_error', operation='provider_pool', error=str(exc))
            return None

    def current_call_id(self):
        stack = getattr(self.local, 'stack', ())
        return stack[-1] if stack else None

    def install(self, provider):
        for name in self.METHODS:
            original = getattr(provider, name)
            signature = inspect.signature(original)

            def make_wrapper(method, func, sig):
                @functools.wraps(func)
                def wrapped(*args, **kwargs):
                    with self.lock:
                        call_id = self.next_id
                        self.next_id += 1
                    stack = getattr(self.local, 'stack', [])
                    parent = stack[-1] if stack else None
                    self.local.stack = stack + [call_id]
                    try:
                        try:
                            bound = sig.bind(*args, **kwargs)
                            bound.apply_defaults()
                            request = _request(method, bound.arguments)
                        except Exception as exc:
                            request = None
                            self._emit('trace_error', operation='provider_request', method=method, error=str(exc))
                        before_pool = self._pool(provider) if method.startswith('remove_') else None
                        self._emit('provider_mutation_begin', call_id=call_id, parent_call_id=parent,
                                   method=method, request=request, pool_before=before_pool, **self._context())
                        result, failure = None, None
                        try:
                            result = func(*args, **kwargs)
                            return result
                        except Exception as exc:
                            failure = {'type': type(exc).__name__, 'message': str(exc)}
                            raise
                        finally:
                            try:
                                result_data = _limited(result, _actor) if method in (
                                    'request_new_actors', 'request_new_batch_actors', 'handle_actor_batch') else None
                            except Exception as exc:
                                result_data = None
                                self._emit('trace_error', operation='provider_result', method=method, error=str(exc))
                            after_pool = self._pool(provider) if method.startswith('remove_') else None
                            self._emit('provider_mutation_end', call_id=call_id, parent_call_id=parent,
                                       method=method, actors_returned=result_data, error=failure,
                                       pool_after=after_pool, **self._context())
                    finally:
                        self.local.stack = stack
                return wrapped
            setattr(provider, name, staticmethod(make_wrapper(name, original, signature)))
