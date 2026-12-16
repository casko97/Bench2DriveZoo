"""Opt-in observations of selected provider spawn inputs and resolved blueprints.

This does not intercept world RPCs or batch responses; observations can race
with the scenario worker and are not an atomic replay journal.
"""
import functools
import inspect
import math
import threading


def _scalar(value):
    if type(value).__module__ == 'numpy' and hasattr(value, 'item'):
        value = value.item()  # Scenarios pick blueprints with numpy.random.choice.
    if value is None or type(value) in (str, bool, int):
        return value
    if type(value) is float and math.isfinite(value):
        return value
    raise ValueError('unsupported spawn argument {}'.format(type(value).__name__))


def _transform(value):
    if value is None:
        return None
    return {'location': [_scalar(float(getattr(value.location, n))) for n in ('x', 'y', 'z')],
            'rotation': [_scalar(float(getattr(value.rotation, n))) for n in ('pitch', 'yaw', 'roll')]}


def _attribute_value(attribute):
    kind = str(attribute.type)
    if kind == 'Bool':
        value = 'true' if attribute.as_bool() else 'false'
    elif kind == 'Int':
        value = str(attribute.as_int())
    elif kind == 'Float':
        number = attribute.as_float()
        if not math.isfinite(number):
            raise ValueError('non-finite blueprint attribute')
        value = repr(number)
    elif kind == 'String':
        value = attribute.as_str()
    elif kind == 'RGBColor':
        color = attribute.as_color()
        value = '{},{},{}'.format(color.r, color.g, color.b)
    else:
        raise ValueError('unsupported blueprint attribute type {}'.format(kind))
    return kind, value


def _blueprint(value):
    attributes = list(value)
    if len(attributes) > 256:
        raise ValueError('blueprint exceeds attribute observation limit')
    result = []
    for attribute in attributes:
        kind, observed = _attribute_value(attribute)
        result.append({'id': str(attribute.id), 'type': kind, 'value': observed,
                       'modifiable': bool(attribute.is_modifiable)})
    if len({item['id'] for item in result}) != len(result):
        raise ValueError('duplicate blueprint attributes')
    return {'id': str(value.id), 'attributes': sorted(result, key=lambda a: a['id'])}


class SpawnRecipeTrace:
    def __init__(self, trace, context, provider_call_id=lambda: None):
        self.trace, self.context, self.provider_call_id = trace, context, provider_call_id
        self.lock, self.local, self.next_id = threading.Lock(), threading.local(), 0

    def _emit(self, kind, **fields):
        try:
            self.trace.emit(kind, **fields)
        except Exception:
            pass

    def _safe(self, operation, function):
        try:
            return function()
        except Exception as exc:
            self._emit('trace_error', operation=operation, error='{}: {}'.format(type(exc).__name__, str(exc)[:300]))
            return None

    def _context(self):
        context = self._safe('spawn_recipe_context', self.context)
        if not isinstance(context, dict) or set(context) != {'frame', 'elapsed_seconds'}:
            self._emit('trace_error', operation='spawn_recipe_context', error='invalid context')
            return {'frame': None, 'elapsed_seconds': None}
        return context

    def install(self, provider, request_signature):
        original_request, original_blueprint = provider.request_new_actor, provider.create_blueprint
        if getattr(original_request, '_feedback_spawn_recipe_trace', False):
            raise ValueError('spawn recipe tracing already installed')
        signature = request_signature if isinstance(request_signature, inspect.Signature) else inspect.signature(request_signature)
        tracer = self

        @functools.wraps(original_request)
        def request(*args, **kwargs):
            with tracer.lock:
                call_id = tracer.next_id
                tracer.next_id += 1
            previous = getattr(tracer.local, 'call_id', None)
            tracer.local.call_id = call_id
            def describe():
                bound = signature.bind(*args, **kwargs)
                bound.apply_defaults()
                values = bound.arguments
                attrs = values['attribute_filter']
                if attrs is not None:
                    if not isinstance(attrs, dict) or len(attrs) > 256:
                        raise ValueError('invalid spawn attribute filter')
                    attrs = {str(key): _scalar(value) for key, value in attrs.items()}
                return {'model': _scalar(values['model']), 'spawn_point': _transform(values['spawn_point']),
                        **{name: _scalar(values[name]) for name in ('rolename', 'autopilot', 'random_location',
                                                                    'color', 'actor_category', 'tick')},
                        'attribute_filter': attrs}
            tracer._emit('spawn_recipe_begin', call_id=call_id, thread_id=threading.get_ident(),
                         request=tracer._safe('spawn_recipe_request', describe), **tracer._context())
            actor, failure = None, None
            try:
                actor = original_request(*args, **kwargs)
                return actor
            except BaseException as exc:
                failure = {'type': type(exc).__name__, 'message': str(exc)[:300]}
                raise
            finally:
                def actor_state():
                    return {'id': actor.id, 'type': actor.type_id, 'attributes': dict(actor.attributes),
                            'transform': _transform(actor.get_transform())} if actor is not None else None
                tracer._emit('spawn_recipe_end', call_id=call_id, thread_id=threading.get_ident(),
                             actor=tracer._safe('spawn_recipe_actor', actor_state), error=failure, **tracer._context())
                tracer.local.call_id = previous

        @functools.wraps(original_blueprint)
        def blueprint(*args, **kwargs):
            value = original_blueprint(*args, **kwargs)
            tracer._emit('spawn_blueprint_resolved', call_id=getattr(tracer.local, 'call_id', None),
                         provider_call_id=tracer._safe('spawn_recipe_provider_call_id', tracer.provider_call_id),
                         thread_id=threading.get_ident(), blueprint=tracer._safe('spawn_recipe_blueprint', lambda: _blueprint(value)),
                         **tracer._context())
            return value

        request._feedback_spawn_recipe_trace = True
        provider.request_new_actor = staticmethod(request)
        provider.create_blueprint = staticmethod(blueprint)
