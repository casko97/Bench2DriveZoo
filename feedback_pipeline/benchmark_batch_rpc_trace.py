"""Observe constructed CARLA spawn commands and batch responses, opt-in only.

Python bindings hide SpawnActor's description and chains after construction.
The wrapper records them while constructed and forwards original CARLA objects
and method arguments unchanged. This does not observe non-batch RPCs or hidden
TM state, nor prove that same-frame observations are atomic.
"""
import copy
import functools
import threading

from .benchmark_spawn_recipe_trace import _blueprint, _transform


class BatchRpcTrace:
    def __init__(self, trace, context, *, max_registered=10000):
        if type(max_registered) is not int or max_registered <= 0:
            raise ValueError('max_registered must be a positive integer')
        self.trace, self.context, self.max_registered = trace, context, max_registered
        self.lock = threading.RLock()
        self.registered = {}  # Strong references prevent object-id reuse.
        self.next_batch = 0
        self.installed = None

    def _emit(self, kind, **fields):
        try:
            self.trace.emit(kind, **fields)
        except Exception:
            pass

    def _safe(self, name, func):
        try:
            return func()
        except Exception as exc:
            self._emit('trace_error', operation=name, error='{}: {}'.format(type(exc).__name__, str(exc)[:300]))
            return None

    def _context(self):
        result = self._safe('batch_rpc_context', self.context)
        if not isinstance(result, dict) or set(result) != {'frame', 'elapsed_seconds'}:
            self._emit('trace_error', operation='batch_rpc_context', error='invalid context')
            return {'frame': None, 'elapsed_seconds': None}
        return result

    def _register(self, obj, recipe):
        with self.lock:
            if len(self.registered) >= self.max_registered and id(obj) not in self.registered:
                raise ValueError('batch command observation limit reached')
            self.registered[id(obj)] = (obj, copy.deepcopy(recipe))

    def _lookup(self, obj):
        with self.lock:
            entry = self.registered.get(id(obj))
            return copy.deepcopy(entry[1]) if entry is not None and entry[0] is obj else None

    @staticmethod
    def _simple(command):
        name = type(command).__name__
        result = {'type': name}
        if name in ('SetAutopilot', 'SetSimulatePhysics', 'SetEnableGravity'):
            result.update(actor_id=int(command.actor_id), enabled=bool(command.enabled))
            if name == 'SetAutopilot':
                result['tm_port'] = int(command.tm_port)
        elif name == 'SetVehicleLightState':
            result.update(actor_id=int(command.actor_id), light_state=int(command.light_state))
        elif name == 'ApplyTransform':
            result.update(actor_id=int(command.actor_id), transform=_transform(command.transform))
        elif name == 'DestroyActor':
            result.update(actor_id=int(command.actor_id))
        else:
            result['unsupported'] = True
        return result

    def install(self, carla):
        if self.installed is not None:
            raise ValueError('batch RPC tracing already installed')
        cls, client = carla.command.SpawnActor, carla.Client
        old_init, old_then, old_batch = cls.__init__, cls.then, client.apply_batch_sync
        tracer = self

        @functools.wraps(old_init)
        def init(obj, *args, **kwargs):
            result = old_init(obj, *args, **kwargs)
            # CARLA's two-argument constructor calls __init__ again with one
            # SpawnActor copy; only the outer call still has its blueprint.
            if len(args) >= 2 or ('transform' in kwargs and (args or 'blueprint' in kwargs)):
                def save():
                    blueprint = args[0] if args else kwargs['blueprint']
                    pose = args[1] if len(args) > 1 else kwargs['transform']
                    parent = args[2] if len(args) > 2 else kwargs.get('parent_id', kwargs.get('parent'))
                    if parent is not None:
                        parent = int(getattr(parent, 'id', parent))
                    tracer._register(obj, {'type': 'SpawnActor', 'blueprint': _blueprint(blueprint),
                                           'transform': _transform(pose), 'parent_id': parent, 'do_after': []})
                tracer._safe('batch_spawn_constructor', save)
            return result

        @functools.wraps(old_then)
        def then(obj, command):
            result = old_then(obj, command)
            def save():
                recipe = tracer._lookup(obj)
                if recipe is None:
                    raise ValueError('spawn command was not observed at construction')
                recipe['do_after'].append(tracer._simple(command))
                # CARLA mutates obj and returns a distinct copy containing the
                # resulting chain. Either object can subsequently be submitted.
                tracer._register(obj, recipe)
                tracer._register(result, recipe)
            tracer._safe('batch_spawn_then', save)
            return result

        @functools.wraps(old_batch)
        def batch(obj, commands, *args, **kwargs):
            with tracer.lock:
                call_id = tracer.next_batch
                tracer.next_batch += 1
            def describe():
                if not isinstance(commands, (list, tuple)):
                    return {'unsupported_iterable': type(commands).__name__}
                result = []
                for command in commands:
                    recipe = tracer._lookup(command)
                    result.append(recipe if recipe is not None else tracer._simple(command))
                return result
            tick = args[0] if args else kwargs.get('do_tick', False)
            tracer._emit('batch_rpc_begin', call_id=call_id, thread_id=threading.get_ident(),
                         commands=tracer._safe('batch_rpc_commands', describe),
                         do_tick=tick, **tracer._context())
            response, failure = None, None
            try:
                response = old_batch(obj, commands, *args, **kwargs)
                return response
            except BaseException as exc:
                failure = {'type': type(exc).__name__, 'message': str(exc)[:300]}
                raise
            finally:
                def describe_response():
                    return [{'actor_id': int(item.actor_id), 'error': str(item.error)} for item in response] if response is not None else None
                tracer._emit('batch_rpc_end', call_id=call_id, thread_id=threading.get_ident(),
                             responses=tracer._safe('batch_rpc_responses', describe_response),
                             error=failure, **tracer._context())

        self.installed = (cls, client, old_init, old_then, old_batch)
        cls.__init__, cls.then, client.apply_batch_sync = init, then, batch

    def uninstall(self):
        if self.installed is None:
            return
        cls, client, old_init, old_then, old_batch = self.installed
        cls.__init__, cls.then, client.apply_batch_sync = old_init, old_then, old_batch
        self.installed = None
        self.registered.clear()
