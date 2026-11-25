from types import SimpleNamespace
import pytest
from feedback_pipeline.controlled_route import freeze_control_prefix, serialize_dense_route


def test_preserves_aligned_route_and_rejects_mismatches():
    opt = SimpleNamespace(value=4)
    transform = SimpleNamespace(location=SimpleNamespace(x=1., y=2., z=3.),
                                rotation=SimpleNamespace(pitch=0., yaw=45., roll=0.))
    gps = [({'lat': 10., 'lon': 11., 'z': 12.}, opt)]
    route = [(transform, opt)]
    result = serialize_dense_route(gps, route)
    assert result[0]['road_option'] == 4
    assert result[0]['gps']['lon'] == 11.
    assert result[0]['rotation']['yaw'] == 45.
    with pytest.raises(ValueError, match='commands'):
        serialize_dense_route(gps, [(transform, SimpleNamespace(value=2))])
    with pytest.raises(ValueError, match='aligned'):
        serialize_dense_route(gps, [])
    transform.location.x = float('nan')
    with pytest.raises(ValueError, match='invalid'):
        serialize_dense_route(gps, route)


def test_freezes_control_prefix_before_source_continues():
    prefix = [{'throttle': 0.5, 'metadata': {'value': 1}}]
    snapshot = freeze_control_prefix(prefix)
    prefix[0]['metadata']['value'] = 2
    prefix.append({'throttle': 0.1})
    assert snapshot == [{'throttle': 0.5, 'metadata': {'value': 1}}]
    with pytest.raises(ValueError):
        freeze_control_prefix([{'steer': float('nan')}])


def test_restores_route_in_receiving_environment_and_rejects_invalid_data():
    from enum import IntEnum
    from feedback_pipeline.controlled_route import deserialize_dense_route
    class Option(IntEnum):
        FOLLOW = 4
    row = {'gps': {'lat': 1., 'lon': 2., 'z': 3.}, 'road_option': 4,
           'location': {'x': 4., 'y': 5., 'z': 6.},
           'rotation': {'pitch': 0., 'yaw': 90., 'roll': 0.}}
    gps, world = deserialize_dense_route([row], lambda loc, rot: (loc, rot), Option)
    assert gps == [(row['gps'], Option.FOLLOW)]
    assert world == [((row['location'], row['rotation']), Option.FOLLOW)]
    row['road_option'] = 99
    with pytest.raises(ValueError, match='unsupported'):
        deserialize_dense_route([row], lambda loc, rot: (loc, rot), Option)
    row['road_option'] = 4
    row['gps']['lat'] = float('nan')
    with pytest.raises(ValueError, match='coordinates'):
        deserialize_dense_route([row], lambda loc, rot: (loc, rot), Option)
