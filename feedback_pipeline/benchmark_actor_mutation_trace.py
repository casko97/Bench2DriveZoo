"""Opt-in observation of selected Python actor mutations; not a replay journal."""
import functools
import math
import sys
import threading


def _vector(value, fields):
    result = [float(getattr(value, field)) for field in fields]
    if not all(math.isfinite(x) for x in result):
        raise ValueError('non-finite actor mutation argument')
    return result


def _argument(name, args, kwargs):
    if name == 'destroy' and not args and not kwargs:
        return None
    if len(args) == 1 and not kwargs:
        value = args[0]
    elif not args and len(kwargs) == 1:
        value = next(iter(kwargs.values()))
    else:
        raise ValueError('unsupported actor mutation arguments')
    if name == 'set_transform':
        return {'location': _vector(value.location, ('x', 'y', 'z')),
                'rotation': _vector(value.rotation, ('pitch', 'yaw', 'roll'))}
    if name in ('set_simulate_physics', 'set_collisions', 'set_enable_gravity'):
        if type(value) is not bool:
            raise ValueError('physics flag is not boolean')
        return value
    if name == 'set_location':
        return _vector(value, ('x', 'y', 'z'))
    if name == 'set_target_angular_velocity':
        return _vector(value, ('x', 'y', 'z'))
    raise ValueError('unsupported actor mutation')


class ActorMutationTrace:
    METHODS = ('set_transform', 'set_location', 'set_simulate_physics', 'set_collisions',
               'set_enable_gravity', 'set_target_angular_velocity', 'destroy')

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
            self._emit('trace_error', operation='actor_mutation_context', error=str(exc))
            return {'frame': None, 'elapsed_seconds': None}

    def _wrap(self, name, original):
        @functools.wraps(original)
        def traced(actor, *args, **kwargs):
            with self.lock:
                call_id = self.next_id
                self.next_id += 1
            try:
                actor_id = int(actor.id)
                actor_type = str(actor.type_id)
                if not actor_type:
                    raise ValueError('actor type is empty')
                argument = _argument(name, args, kwargs)
            except Exception as exc:
                actor_id, actor_type, argument = None, None, None
                self._emit('trace_error', operation='actor_mutation_arguments', error=str(exc))
            try:
                caller = sys._getframe(1)
                origin = {'function': caller.f_code.co_name, 'file': caller.f_code.co_filename,
                          'line': caller.f_lineno}
            except (ValueError, AttributeError):
                origin = None
            self._emit('actor_mutation_begin', call_id=call_id, thread_id=threading.get_ident(),
                       method=name, actor_id=actor_id, actor_type=actor_type,
                       argument=argument, caller=origin, **self._context())
            error, returned = None, None
            try:
                returned = original(actor, *args, **kwargs)
                return returned
            except BaseException as exc:
                error = {'type': type(exc).__name__, 'message': str(exc)[:300]}
                raise
            finally:
                self._emit('actor_mutation_end', call_id=call_id, thread_id=threading.get_ident(),
                           method=name, actor_id=actor_id, actor_type=actor_type,
                           returned_none=(returned is None) if error is None else None,
                           returned_bool=(returned if error is None and type(returned) is bool else None),
                           error=error, **self._context())
        traced._feedback_actor_mutation_trace = True
        return traced

    def install(self, actor_class):
        if self.installed is not None:
            raise ValueError('actor mutation trace already installed')
        originals = {name: getattr(actor_class, name) for name in self.METHODS}
        if any(getattr(method, '_feedback_actor_mutation_trace', False) for method in originals.values()):
            raise ValueError('actor mutation method already traced')
        changed = []
        try:
            for name, original in originals.items():
                setattr(actor_class, name, self._wrap(name, original))
                changed.append(name)
        except Exception:
            for name in changed:
                setattr(actor_class, name, originals[name])
            raise
        self.installed = (actor_class, originals)

    def uninstall(self):
        if self.installed is not None:
            cls, originals = self.installed
            for name, original in originals.items():
                setattr(cls, name, original)
            self.installed = None
