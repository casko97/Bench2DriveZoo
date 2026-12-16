"""Opt-in, source-guarded capture of one background-destruction call path.

This substitutes a narrowly verified method so it can observe Python-visible
RPC returns. It changes the instrumented execution path and is not a general
benchmark lifecycle journal.
"""
import ast
import functools
import hashlib
import inspect
import sys
import textwrap
import threading

from .benchmark_background_trace import _actor_observation

_EXPECTED = '''
def _destroy_actor(self, actor):
    self._remove_actor_info(actor)
    try:
        actor.set_autopilot(False, self._tm_port)
        actor.destroy()
    except RuntimeError:
        pass
'''


def _shape(source):
    tree = ast.parse(textwrap.dedent(source))
    if len(tree.body) != 1 or not isinstance(tree.body[0], ast.FunctionDef):
        raise ValueError('expected one background method')
    function = tree.body[0]
    if (function.body and isinstance(function.body[0], ast.Expr) and
            isinstance(function.body[0].value, ast.Constant) and isinstance(function.body[0].value.value, str)):
        function.body.pop(0)
    return ast.dump(tree, include_attributes=False)


def verify_source(method):
    """Reject wrapping, source unavailability or any unrecognized code shape."""
    if (getattr(method, '_feedback_background_trace', False) or
            getattr(method, '_feedback_background_rpc_trace', False) or hasattr(method, '__wrapped__')):
        raise ValueError('background method is already instrumented or wrapped')
    try:
        source = inspect.getsource(method)
        shape = _shape(source)
    except (OSError, TypeError, SyntaxError, IndentationError) as exc:
        raise ValueError('cannot verify background method source') from exc
    if shape != _shape(_EXPECTED):
        raise ValueError('background method source differs from the verified protocol')
    return hashlib.sha256(source.encode('utf-8')).hexdigest()


def _response(value):
    if value is None or type(value) is bool:
        return {'value': value, 'type': type(value).__name__}
    return {'unavailable_type': type(value).__name__}


def _caller():
    """Record the immediate Python callsite without inspecting its locals."""
    try:
        frame = sys._getframe(2)
        return {'function': frame.f_code.co_name, 'file': frame.f_code.co_filename,
                'line': frame.f_lineno}
    except (ValueError, AttributeError):
        return None


class BackgroundRpcTrace:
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
            value = self.context()
            if not isinstance(value, dict) or set(value) != {'frame', 'elapsed_seconds'}:
                raise ValueError('invalid trace context')
            return value
        except Exception as exc:
            self._emit('trace_error', operation='background_rpc_context', error=str(exc))
            return {'frame': None, 'elapsed_seconds': None}

    def install(self, behavior_class):
        original = behavior_class._destroy_actor
        self.source_sha256 = verify_source(original)

        @functools.wraps(original)
        def traced(behavior, actor):
            with self.lock:
                call_id = self.next_id
                self.next_id += 1
            before = _actor_observation(actor)
            self._emit('background_rpc_begin', call_id=call_id, actor=before, caller=_caller(),
                       source_sha256=self.source_sha256, **self._context())
            autopilot = {'issued': False}
            destroy = {'issued': False}
            swallowed = None
            method_error = None
            try:
                # This ordering and exception boundary are source-verified.
                behavior._remove_actor_info(actor)
                try:
                    autopilot['issued'] = True
                    autopilot['enabled'] = False
                    autopilot['context_before'] = self._context()
                    autopilot_call = actor.set_autopilot
                    tm_port = behavior._tm_port
                    autopilot['tm_port'] = tm_port if type(tm_port) is int else {'unavailable_type': type(tm_port).__name__}
                    autopilot['response'] = _response(autopilot_call(False, tm_port))
                    autopilot['context_after'] = self._context()
                    destroy['issued'] = True
                    destroy['context_before'] = self._context()
                    destroy['response'] = _response(actor.destroy())
                    destroy['context_after'] = self._context()
                except RuntimeError as exc:
                    swallowed = {'type': type(exc).__name__, 'message': str(exc),
                                 'phase': 'destroy' if destroy['issued'] else 'autopilot'}
                    if destroy['issued']:
                        destroy['context_after'] = self._context()
                    else:
                        autopilot['context_after'] = self._context()
            except BaseException as exc:
                method_error = {'type': type(exc).__name__, 'message': str(exc)}
                raise
            finally:
                self._emit('background_rpc_end', call_id=call_id, actor=_actor_observation(actor),
                           autopilot=autopilot, destroy=destroy, swallowed_runtime_error=swallowed,
                           method_error=method_error, **self._context())

        traced._feedback_background_rpc_trace = True
        behavior_class._destroy_actor = traced
        return self.source_sha256
