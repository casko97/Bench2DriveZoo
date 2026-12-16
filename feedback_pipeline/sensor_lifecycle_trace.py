"""Observe navigation sensor registration and delivered measurements."""
import math
import threading


def install_navigation_sensor_lifecycle(callback_class, trace, world_context):
    """Record callbacks without changing delivery; observations do not expose RNG state."""
    original_init, original_call = callback_class.__init__, callback_class.__call__
    lock = threading.Lock()
    active = [True]
    types = {'sensor.other.gnss', 'sensor.other.imu'}

    def safe_emit(kind, **fields):
        try:
            trace.emit(kind, **fields)
        except Exception:
            # Never prevent the benchmark callback from running.
            pass

    def observed_init(callback, tag, sensor_type, sensor, data_provider):
        original_init(callback, tag, sensor_type, sensor, data_provider)
        if sensor_type not in types:
            return
        try:
            context = world_context()
            metadata = {'tag': tag, 'sensor_type': sensor_type, 'sensor_id': int(sensor.id),
                        'attributes': dict(sensor.attributes), 'registration_context': context}
            callback._feedback_lifecycle = {'metadata': metadata, 'count': 0}
            safe_emit('navigation_sensor_registered', **metadata)
        except Exception as exc:
            safe_emit('navigation_sensor_observation_error', tag=tag, sensor_type=sensor_type,
                      stage='registration', error='{}: {}'.format(type(exc).__name__, exc))

    def observed_call(callback, data):
        try:
            state = getattr(callback, '_feedback_lifecycle', None)
            if state is not None:
                frame, timestamp = data.frame, float(data.timestamp)
                if type(frame) is not int or not math.isfinite(timestamp):
                    raise ValueError('invalid navigation sensor header')
                with lock:
                    if active[0]:
                        state['count'] += 1
                        meta = state['metadata']
                        safe_emit('navigation_sensor_callback', tag=meta['tag'], sensor_type=meta['sensor_type'],
                                  sensor_id=meta['sensor_id'], frame=frame, timestamp=timestamp,
                                  callback_index=state['count'])
        except Exception as exc:
            with lock:
                if active[0]:
                    safe_emit('navigation_sensor_observation_error', tag=getattr(callback, '_tag', None),
                              stage='callback', error='{}: {}'.format(type(exc).__name__, exc))
        return original_call(callback, data)

    callback_class.__init__, callback_class.__call__ = observed_init, observed_call
    def stop():
        with lock:
            active[0] = False
    return stop
