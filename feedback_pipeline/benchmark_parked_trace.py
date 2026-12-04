"""Opt-in method and list observations for direct parked-vehicle batches."""
import functools
import math
import threading

MAX_ITEMS = 64


def _scalar(value):
    if value is None or type(value) in (str, bool, int):
        return value
    if type(value) is float and math.isfinite(value):
        return value
    return {'unavailable_type': type(value).__name__}


def _slot(slot):
    if not isinstance(slot, dict):
        return {'unavailable_type': type(slot).__name__}
    result = {}
    for key in ('location', 'rotation'):
        value = slot.get(key)
        result[key] = [_scalar(item) for item in value] if isinstance(value, (list, tuple)) else None
    for key in ('mesh', 'tilex', 'tiley'):
        if key in slot:
            result[key] = _scalar(slot[key])
    return result


def _bounded(values, describe):
    if not isinstance(values, (list, tuple)):
        raise TypeError('expected a list or tuple')
    return {'count': len(values), 'items': [describe(item) for item in values[:MAX_ITEMS]],
            'truncated': len(values) > MAX_ITEMS}


class ParkedVehicleTrace:
    """Observe RouteScenario.spawn_parked_vehicles without intercepting its batch."""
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
            value = self.context()
            if not isinstance(value, dict) or set(value) != {'frame', 'elapsed_seconds'}:
                raise ValueError('invalid trace context')
            return value
        except Exception as exc:
            self._emit('trace_error', operation='parked_context', error=str(exc))
            return {'frame': None, 'elapsed_seconds': None}

    def _snapshot(self, route):
        try:
            return {'parked_actor_ids': _bounded(route._parked_ids, _scalar),
                    'available_slots': _bounded(route.available_parking_locations, _slot)}
        except Exception as exc:
            self._emit('trace_error', operation='parked_snapshot', error=str(exc))
            return None

    def install(self, route_class):
        original = route_class.spawn_parked_vehicles
        if getattr(original, '_feedback_parked_trace', False):
            raise ValueError('parked-vehicle tracing is already installed')

        @functools.wraps(original)
        def wrapped(route, *args, **kwargs):
            with self.lock:
                call_id = self.next_id
                self.next_id += 1
            try:
                # The evaluator's existing worker wrapper hides the signature.
                ego = args[0] if args else kwargs['ego_vehicle']
                distance = args[1] if len(args) > 1 else kwargs.get('max_scenario_distance', 10)
                request = {'ego_actor_id': _scalar(ego.id), 'max_scenario_distance': _scalar(distance)}
            except Exception as exc:
                request = None
                self._emit('trace_error', operation='parked_request', error=str(exc))
            self._emit('parked_spawn_begin', call_id=call_id, request=request,
                       observation=self._snapshot(route), **self._context())
            failure = None
            try:
                return original(route, *args, **kwargs)
            except BaseException as exc:
                failure = {'type': type(exc).__name__, 'message': str(exc)}
                raise
            finally:
                self._emit('parked_spawn_end', call_id=call_id, method_error=failure,
                           observation=self._snapshot(route), **self._context())
        wrapped._feedback_parked_trace = True
        route_class.spawn_parked_vehicles = wrapped
