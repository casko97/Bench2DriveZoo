"""Observe Python walker controls without changing their execution."""
import functools
import math
import sys
import threading


class WalkerControlTrace:
    def __init__(self, trace, context):
        self.trace, self.context = trace, context
        self.lock, self.next_id, self.installed = threading.Lock(), 0, None

    def _emit(self, kind, **fields):
        try:
            self.trace.emit(kind, **fields)
        except Exception:
            pass

    def _context(self):
        try:
            value = self.context()
            if not isinstance(value, dict) or set(value) != {'frame', 'elapsed_seconds'}:
                raise ValueError('invalid trace context')
            return value
        except Exception as exc:
            self._emit('trace_error', operation='walker_control_context', error=str(exc))
            return {'frame': None, 'elapsed_seconds': None}

    def install(self, walker_class):
        if self.installed is not None:
            raise ValueError('walker control trace already installed')
        original = walker_class.apply_control
        if getattr(original, '_feedback_walker_control_trace', False):
            raise ValueError('walker control already traced')

        @functools.wraps(original)
        def traced(actor, *args, **kwargs):
            with self.lock:
                call_id = self.next_id
                self.next_id += 1
            try:
                if len(args) == 1 and not kwargs:
                    control = args[0]
                elif not args and set(kwargs) == {'control'}:
                    control = kwargs['control']
                else:
                    raise ValueError('unsupported walker control arguments')
                actor_id, actor_type = int(actor.id), str(actor.type_id)
                direction = [float(getattr(control.direction, name)) for name in ('x', 'y', 'z')]
                speed = float(control.speed)
                if not actor_type or not all(math.isfinite(x) for x in direction + [speed]):
                    raise ValueError('invalid walker control')
                if type(control.jump) is not bool:
                    raise ValueError('walker jump is not boolean')
                payload = {'direction': direction, 'speed': speed, 'jump': control.jump}
            except Exception as exc:
                actor_id, actor_type, payload = None, None, None
                self._emit('trace_error', operation='walker_control_arguments', error=str(exc))
            try:
                caller = sys._getframe(1)
                origin = {'function': caller.f_code.co_name, 'file': caller.f_code.co_filename,
                          'line': caller.f_lineno}
            except (ValueError, AttributeError):
                origin = None
            self._emit('walker_control_begin', call_id=call_id, thread_id=threading.get_ident(),
                       actor_id=actor_id, actor_type=actor_type, control=payload, caller=origin,
                       **self._context())
            error, returned = None, None
            try:
                returned = original(actor, *args, **kwargs)
                return returned
            except BaseException as exc:
                error = {'type': type(exc).__name__, 'message': str(exc)[:300]}
                raise
            finally:
                self._emit('walker_control_end', call_id=call_id, thread_id=threading.get_ident(),
                           actor_id=actor_id, actor_type=actor_type,
                           returned_none=(returned is None) if error is None else None,
                           error=error, **self._context())
        traced._feedback_walker_control_trace = True
        setattr(walker_class, 'apply_control', traced)
        self.installed = (walker_class, original)

    def uninstall(self):
        if self.installed is not None:
            cls, original = self.installed
            setattr(cls, 'apply_control', original)
            self.installed = None
