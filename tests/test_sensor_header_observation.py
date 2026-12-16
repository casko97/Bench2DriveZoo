from types import SimpleNamespace

import pytest

from feedback_pipeline.sensor_header_observation import SensorHeaderObserver, install_sensor_header_observer


def measurement(frame, timestamp):
    return SimpleNamespace(frame=frame, timestamp=timestamp,
        transform=SimpleNamespace(location=SimpleNamespace(x=1, y=2, z=3),
                                  rotation=SimpleNamespace(pitch=4, yaw=5, roll=6)))


def test_header_observer_preserves_callback_and_reports_timing():
    class Interface:
        pass
    class Callback:
        def __init__(self, provider):
            self._data_provider, self._tag = provider, 'CAM_FRONT'
        def __call__(self, data):
            return data.frame
    observer, interface = SensorHeaderObserver(), Interface()
    install_sensor_header_observer(Callback, observer)
    callback = Callback(interface)
    assert callback(measurement(10, .55)) == 10
    result = observer.observe(interface, {'CAM_FRONT': (10, object())}, ['CAM_FRONT'], 10, .5)
    assert result['CAM_FRONT']['aligned'] is False
    assert result['CAM_FRONT']['timestamp_difference_seconds'] == pytest.approx(.05)
    assert result['CAM_FRONT']['location'] == {'x': 1., 'y': 2., 'z': 3.}
    callback(measurement(11, .55))
    result = observer.observe(interface, {'CAM_FRONT': (11, object())}, ['CAM_FRONT'], 11, .55)
    assert result['CAM_FRONT']['aligned'] is True
    callback(measurement(11, .55))
    assert observer.observe(interface, {'CAM_FRONT': (11, None)}, ['CAM_FRONT'], 11, .55)['CAM_FRONT']['status'] == 'duplicate_header'


def test_bounded_headers_and_missing_inputs():
    class Interface:
        pass
    observer, interface = SensorHeaderObserver(1), Interface()
    observer.record(interface, 'CAM_FRONT', measurement(1, .05))
    observer.record(interface, 'CAM_FRONT', measurement(2, .10))
    result = observer.observe(interface, {'CAM_FRONT': (1, None)}, ['CAM_FRONT', 'LIDAR_TOP'], 1, .05)
    assert result['CAM_FRONT']['status'] == 'unavailable'
    assert result['LIDAR_TOP']['status'] == 'unavailable'
