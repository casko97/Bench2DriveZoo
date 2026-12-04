"""Opt-in observations of ScenarioRunner's direct background destruction path.

This records method boundaries and actor status, not individual CARLA RPC
responses or a complete lifecycle journal.
"""
import functools
import threading


def _actor_observation(actor):
    """Read available proxy fields without interpreting liveness as RPC proof."""
    result = {}
    for key, attribute in (('id', 'id'), ('type', 'type_id'), ('alive', 'is_alive')):
        try:
            value = getattr(actor, attribute)
            if key == 'id' and type(value) is not int:
                raise TypeError('actor id is not an integer')
            if key == 'type' and not isinstance(value, str):
                raise TypeError('actor type is not a string')
            if key == 'alive' and type(value) is not bool:
                raise TypeError('actor alive is not a boolean')
            result[key] = value
        except Exception as exc:
            result[key] = None
            result[key + '_error'] = '{}: {}'.format(type(exc).__name__, exc)
    return result


class BackgroundDestructionTrace:
    """Observe BackgroundBehavior._destroy_actor without changing its behavior."""
    def __init__(self, trace, context):
        self.trace, self.context = trace, context
        self.lock = threading.Lock()
        self.next_id = 0

    def _emit(self, kind, **fields):
        try:
            self.trace.emit(kind, **fields)
        except Exception:
            # Instrumentation must not change the behavior being observed.
            pass

    def _context(self):
        try:
            value = self.context()
            if not isinstance(value, dict) or set(value) != {'frame', 'elapsed_seconds'}:
                raise ValueError('invalid trace context')
            return value
        except Exception as exc:
            self._emit('trace_error', operation='background_context', error=str(exc))
            return {'frame': None, 'elapsed_seconds': None}

    def install(self, behavior_class):
        original = behavior_class._destroy_actor
        if getattr(original, '_feedback_background_trace', False):
            raise ValueError('background destruction tracing is already installed')

        @functools.wraps(original)
        def wrapped(behavior, actor, *args, **kwargs):
            with self.lock:
                call_id = self.next_id
                self.next_id += 1
            before = _actor_observation(actor)
            try:
                tm_port = getattr(behavior, '_tm_port', None)
                tm_port = tm_port if type(tm_port) is int else None
            except Exception:
                tm_port = None
            self._emit('background_destroy_begin', call_id=call_id, actor=before,
                       observed_tm_port=tm_port, **self._context())
            failure = None
            try:
                return original(behavior, actor, *args, **kwargs)
            except BaseException as exc:
                failure = {'type': type(exc).__name__, 'message': str(exc)}
                raise
            finally:
                after = _actor_observation(actor)
                self._emit('background_destroy_end', call_id=call_id, actor=after,
                           method_error=failure, **self._context())

        wrapped._feedback_background_trace = True
        behavior_class._destroy_actor = wrapped
