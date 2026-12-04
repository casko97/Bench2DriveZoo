"""Experimental observations of calls through a background behavior's TM proxy.

This is a diagnostic prototype, not a complete or replayable TM journal.
"""
import functools
import math
import threading


def _value(value):
    if value is None or type(value) in (bool, int, str):
        return value
    if type(value) is float:
        if not math.isfinite(value):
            raise ValueError('non-finite float')
        return value
    if isinstance(value, (tuple, list)):
        return [_value(item) for item in value]
    # CARLA actor proxies have an integer id; locations have x/y/z.
    actor_id = getattr(value, 'id', None)
    if type(actor_id) is int:
        return {'actor_id': actor_id}
    if all(hasattr(value, coordinate) for coordinate in ('x', 'y', 'z')):
        return {'location': [_value(float(getattr(value, coordinate))) for coordinate in ('x', 'y', 'z')]}
    raise TypeError('unsupported value type {}'.format(type(value).__name__))


class BackgroundTrafficManagerTrace:
    """Install after construction, observing subsequent calls through _tm only."""
    def __init__(self, trace, context):
        self.trace, self.context = trace, context
        self.lock = threading.Lock()
        self.next_id = 0

    def _emit(self, kind, **fields):
        try:
            self.trace.emit(kind, **fields)
        except Exception:
            pass

    def _context(self):
        try:
            context = self.context()
            if not isinstance(context, dict) or set(context) != {'frame', 'elapsed_seconds'}:
                raise ValueError('invalid trace context')
            return context
        except Exception as exc:
            self._emit('trace_error', operation='background_tm_context', error=str(exc))
            return {'frame': None, 'elapsed_seconds': None}

    def _serialize(self, value):
        try:
            return _value(value)
        except Exception as exc:
            self._emit('trace_error', operation='background_tm_value', error=str(exc))
            return None

    def proxy(self, traffic_manager):
        tracer = self

        class Proxy:
            def __getattr__(self, name):
                method = getattr(traffic_manager, name)
                if not callable(method):
                    return method

                @functools.wraps(method)
                def call(*args, **kwargs):
                    with tracer.lock:
                        call_id = tracer.next_id
                        tracer.next_id += 1
                    tracer._emit('background_tm_begin', call_id=call_id, method=name,
                                 thread_id=threading.get_ident(),
                                 args=tracer._serialize(args),
                                 kwargs={key: tracer._serialize(value) for key, value in kwargs.items()},
                                 **tracer._context())
                    error = None
                    result = None
                    try:
                        result = method(*args, **kwargs)
                        return result
                    except BaseException as exc:
                        error = {'type': type(exc).__name__, 'message': str(exc)}
                        raise
                    finally:
                        tracer._emit('background_tm_end', call_id=call_id, method=name,
                                     thread_id=threading.get_ident(),
                                     result=tracer._serialize(result), method_error=error,
                                     **tracer._context())
                return call
        return Proxy()

    def install(self, behavior_class):
        original = behavior_class.__init__
        if getattr(original, '_feedback_background_tm_trace', False):
            raise ValueError('background TM tracing is already installed')

        @functools.wraps(original)
        def wrapped(behavior, *args, **kwargs):
            original(behavior, *args, **kwargs)
            behavior._tm = self.proxy(behavior._tm)

        wrapped._feedback_background_tm_trace = True
        behavior_class.__init__ = wrapped
