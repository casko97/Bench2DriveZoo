"""Bounded observation of CARLA sensor headers without changing agent inputs."""
from collections import OrderedDict
import math
import threading
import weakref


class SensorHeaderObserver:
    def __init__(self, max_per_interface=1024):
        if type(max_per_interface) is not int or max_per_interface < 1:
            raise ValueError('invalid sensor header buffer capacity')
        self.max_per_interface = max_per_interface
        self.lock = threading.Lock()
        self.entries = weakref.WeakKeyDictionary()

    def record(self, interface, tag, data):
        if not isinstance(tag, str) or not hasattr(data, 'timestamp') or not hasattr(data, 'transform'):
            return
        try:
            frame, timestamp, pose = data.frame, float(data.timestamp), data.transform
            xyz = [float(getattr(pose.location, key)) for key in ('x', 'y', 'z')]
            rot = [float(getattr(pose.rotation, key)) for key in ('pitch', 'yaw', 'roll')]
            if type(frame) is not int or not math.isfinite(timestamp) or not all(math.isfinite(x) for x in xyz + rot):
                raise ValueError('invalid sensor header')
            row = {'status': 'observed_header', 'frame': frame, 'timestamp': timestamp,
                   'location': dict(zip(('x', 'y', 'z'), xyz)),
                   'rotation_degrees': dict(zip(('pitch', 'yaw', 'roll'), rot))}
        except (AttributeError, TypeError, ValueError, RuntimeError) as exc:
            frame = getattr(data, 'frame', None)
            row = {'status': 'invalid_header', 'frame': frame, 'reason': str(exc)}
        if type(frame) is not int:
            return
        with self.lock:
            values = self.entries.setdefault(interface, OrderedDict())
            key = (tag, frame)
            if key in values:
                values[key] = {'status': 'duplicate_header', 'frame': frame}
            else:
                values[key] = row
            while len(values) > self.max_per_interface:
                values.popitem(last=False)

    def observe(self, interface, input_data, names, snapshot_frame, elapsed_seconds):
        result = {}
        with self.lock:
            values = self.entries.get(interface, {})
            for name in names:
                value = input_data.get(name)
                frame = value[0] if value is not None else None
                row = dict(values.get((name, frame), {'status': 'unavailable', 'frame': frame}))
                if row['status'] == 'observed_header':
                    delta = row['timestamp'] - elapsed_seconds
                    row.update(snapshot_frame=snapshot_frame, timestamp_difference_seconds=delta,
                               aligned=(frame == snapshot_frame and abs(delta) <= 1e-5))
                result[name] = row
        return result


def install_sensor_header_observer(callback_class, observer):
    original = callback_class.__call__
    def observed(callback, data):
        try:
            observer.record(callback._data_provider, callback._tag, data)
        except Exception:
            # Observation must never prevent the benchmark callback from running.
            pass
        return original(callback, data)
    callback_class.__call__ = observed
    return original
