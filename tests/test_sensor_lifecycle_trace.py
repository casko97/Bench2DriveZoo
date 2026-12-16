from types import SimpleNamespace

from feedback_pipeline.sensor_lifecycle_trace import install_navigation_sensor_lifecycle
from feedback_pipeline.sensor_header_observation import SensorHeaderObserver, install_sensor_header_observer


def test_observes_registration_and_callbacks_without_changing_delivery():
    class Trace:
        def __init__(self):
            self.rows = []
        def emit(self, kind, **fields):
            self.rows.append((kind, fields))
    class Callback:
        def __init__(self, tag, sensor_type, sensor, provider):
            self._tag = tag
        def __call__(self, data):
            return data.frame
    trace = Trace()
    stop = install_navigation_sensor_lifecycle(Callback, trace, lambda: {'frame': 42, 'elapsed_seconds': 2.1})
    callback = Callback('GPS', 'sensor.other.gnss', SimpleNamespace(id=5, attributes={'noise_seed': '0'}), None)
    assert callback(SimpleNamespace(frame=43, timestamp=2.15)) == 43
    assert callback(SimpleNamespace(frame=44, timestamp=2.2)) == 44
    assert trace.rows[0][1]['registration_context']['frame'] == 42
    assert [row[1]['callback_index'] for row in trace.rows[1:]] == [1, 2]
    assert trace.rows[1][1]['sensor_id'] == 5
    camera = Callback('CAM_FRONT', 'sensor.camera.rgb', object(), None)
    assert camera(SimpleNamespace(frame=45, timestamp=2.25)) == 45
    assert len(trace.rows) == 3
    stop()
    assert callback(SimpleNamespace(frame=46, timestamp=2.3)) == 46
    assert len(trace.rows) == 3


def test_observer_failure_does_not_prevent_original_callback():
    class BrokenTrace:
        def emit(self, *args, **kwargs):
            raise RuntimeError('writer failed')
    class Callback:
        def __init__(self, tag, sensor_type, sensor, provider):
            self._tag = tag
        def __call__(self, data):
            return 'delivered'
    install_navigation_sensor_lifecycle(Callback, BrokenTrace(), lambda: {'frame': 1})
    callback = Callback('GPS', 'sensor.other.gnss', SimpleNamespace(id=1, attributes={}), None)
    assert callback(SimpleNamespace(frame=2, timestamp=0.1)) == 'delivered'
    assert callback(SimpleNamespace(frame='bad', timestamp=0.1)) == 'delivered'


def test_header_observer_can_run_with_lifecycle_observer():
    class Interface:
        pass
    class Trace:
        def __init__(self):
            self.rows = []
        def emit(self, kind, **fields):
            self.rows.append((kind, fields))
    class Callback:
        def __init__(self, tag, sensor_type, sensor, provider):
            self._tag, self._data_provider = tag, provider
        def __call__(self, data):
            return data.frame
    header, trace, interface = SensorHeaderObserver(), Trace(), Interface()
    install_sensor_header_observer(Callback, header)
    install_navigation_sensor_lifecycle(Callback, trace, lambda: {'frame': 9})
    callback = Callback('GPS', 'sensor.other.gnss', SimpleNamespace(id=1, attributes={}), interface)
    data = SimpleNamespace(frame=10, timestamp=.5,
        transform=SimpleNamespace(location=SimpleNamespace(x=0, y=0, z=0),
                                  rotation=SimpleNamespace(pitch=0, yaw=0, roll=0)))
    assert callback(data) == 10
    assert header.observe(interface, {'GPS': (10, None)}, ['GPS'], 10, .5)['GPS']['aligned']
    assert trace.rows[1][1]['callback_index'] == 1
