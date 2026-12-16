"""Opt-in observation of Python calls to CARLA actor target velocity."""
import functools
import math
import sys
import threading


class TargetVelocityTrace:
    def __init__(self, trace, context):
        self.trace, self.context = trace, context
        self.lock = threading.Lock()
        self.next_id = 0
        self.installed = None

    def _emit(self, kind, **kwargs):
        try:
            self.trace.emit(kind, **kwargs)
        except Exception:
            pass

    def _context(self):
        try:
            value = self.context()
            if not isinstance(value, dict) or set(value) != {'frame', 'elapsed_seconds'}:
                raise ValueError('invalid context')
            return value
        except Exception as exc:
            self._emit('trace_error', operation='target_velocity_context', error=str(exc))
            return {'frame': None, 'elapsed_seconds': None}

    def install(self, actor_class):
        if self.installed is not None:
            raise ValueError('target velocity trace is already installed')
        original = actor_class.set_target_velocity
        if getattr(original, '_feedback_target_velocity_trace', False):
            raise ValueError('target velocity method is already traced')
        tracer = self

        @functools.wraps(original)
        def traced(actor, velocity):
            with tracer.lock:
                call_id = tracer.next_id
                tracer.next_id += 1
            try:
                values = [float(velocity.x), float(velocity.y), float(velocity.z)]
                if not all(math.isfinite(value) for value in values):
                    raise ValueError('non-finite velocity')
                actor_id = int(actor.id)
            except Exception as exc:
                values, actor_id = None, None
                tracer._emit('trace_error', operation='target_velocity_arguments', error=str(exc))
            try:
                caller = sys._getframe(1)
                origin = {'function': caller.f_code.co_name, 'file': caller.f_code.co_filename,
                          'line': caller.f_lineno}
            except (ValueError, AttributeError):
                origin = None
            tracer._emit('target_velocity_begin', call_id=call_id, thread_id=threading.get_ident(),
                         actor_id=actor_id, velocity=values, caller=origin, **tracer._context())
            error, returned = None, None
            try:
                returned = original(actor, velocity)
                return returned
            except BaseException as exc:
                error = {'type': type(exc).__name__, 'message': str(exc)[:300]}
                raise
            finally:
                tracer._emit('target_velocity_end', call_id=call_id, thread_id=threading.get_ident(),
                             actor_id=actor_id, returned_none=(returned is None) if error is None else None,
                             error=error, **tracer._context())

        traced._feedback_target_velocity_trace = True
        actor_class.set_target_velocity = traced
        self.installed = (actor_class, original)

    def uninstall(self):
        if self.installed is not None:
            cls, original = self.installed
            cls.set_target_velocity = original
            self.installed = None
