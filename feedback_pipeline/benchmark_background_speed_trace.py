"""Capture the limited speed-state inputs at the real method boundary."""
import functools
import hashlib
import inspect
import threading

from .background_speed_state import capture_speed_state


class BackgroundSpeedTrace:
    def __init__(self, trace, context):
        self.trace, self.context = trace, context
        self.lock = threading.Lock()
        self.next_id = 0
        self.source_sha256 = None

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
            self._emit('trace_error', operation='background_speed_context', error=str(exc))
            return {'frame': None, 'elapsed_seconds': None}

    def install(self, behavior_class):
        original = behavior_class._set_actors_speed
        if getattr(original, '_feedback_background_speed_trace', False) or hasattr(original, '__wrapped__'):
            raise ValueError('background speed method is already wrapped')
        self.source_sha256 = hashlib.sha256(inspect.getsource(original).encode()).hexdigest()

        @functools.wraps(original)
        def wrapped(behavior, *args, **kwargs):
            with self.lock:
                ident = self.next_id
                self.next_id += 1
            try:
                state = capture_speed_state(behavior)
            except Exception as exc:
                state = None
                self._emit('trace_error', operation='background_speed_state', error=str(exc))
            thread_id = threading.get_ident()
            self._emit('background_speed_begin', call_id=ident, thread_id=thread_id, state=state,
                       source_sha256=self.source_sha256, **self._context())
            error = None
            try:
                return original(behavior, *args, **kwargs)
            except BaseException as exc:
                error = {'type': type(exc).__name__, 'message': str(exc)}
                raise
            finally:
                self._emit('background_speed_end', call_id=ident, thread_id=thread_id,
                           method_error=error, **self._context())
        wrapped._feedback_background_speed_trace = True
        behavior_class._set_actors_speed = wrapped
