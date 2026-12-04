"""Bounded observations of the opt-in corrected provider batch path."""
import threading

from .benchmark_provider_trace import _actor, _command, _limited


class ProviderBatchFixTrace:
    def __init__(self, trace, context, parent_context=None):
        self.trace, self.context, self.parent_context = trace, context, parent_context
        self.lock, self.next_id = threading.Lock(), 0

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
            self._emit('trace_error', operation='provider_batch_fix_context', error=str(exc))
            return {'frame': None, 'elapsed_seconds': None}

    def begin(self, batch, tick):
        with self.lock:
            ident = self.next_id
            self.next_id += 1
        try:
            commands = _limited(batch, _command)
        except Exception as exc:
            commands = None
            self._emit('trace_error', operation='provider_batch_fix_commands', error=str(exc))
        try:
            parent = self.parent_context() if self.parent_context is not None else None
            if parent is not None and type(parent) is not int:
                raise ValueError('invalid parent call ID')
        except Exception as exc:
            parent = None
            self._emit('trace_error', operation='provider_batch_fix_parent', error=str(exc))
        self._emit('provider_batch_fix_begin', call_id=ident, parent_call_id=parent, thread_id=threading.get_ident(),
                   tick=tick, commands=commands, **self._context())
        return ident, parent

    def end(self, token, batch, responses, actors, pairs, error):
        ident, parent = token
        try:
            response_data = _limited(responses, lambda r: {'actor_id': r.actor_id, 'error': str(r.error)})
            actor_data = _limited(actors, _actor)
            indices = {id(command): index for index, command in enumerate(batch)}
            pair_data = _limited(pairs, lambda pair: {'actor_id': pair[0].id, 'command_index': indices[id(pair[1])]})
        except Exception as exc:
            response_data, actor_data, pair_data = None, None, None
            self._emit('trace_error', operation='provider_batch_fix_result', error=str(exc))
        self._emit('provider_batch_fix_end', call_id=ident, parent_call_id=parent, thread_id=threading.get_ident(),
                   responses=response_data, returned_actors=actor_data, completed_registrations=pair_data,
                   method_error=error, **self._context())
