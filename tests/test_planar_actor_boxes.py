import pytest
from feedback_pipeline.planar_actor_boxes import footprint, separating_axis_gap


def make_box(x=0, y=0, yaw=0, ox=0, oy=0, ex=2, ey=1, box_yaw=0):
    actor = {'transform': {'location': [x, y, 0], 'rotation': [0, yaw, 0]}}
    box = {'location': {'x': ox, 'y': oy}, 'extent': {'x': ex, 'y': ey},
           'rotation_degrees': {'yaw': box_yaw}}
    return footprint(actor, box)


def test_separated_touching_and_overlapping_boxes():
    a = make_box()
    assert separating_axis_gap(a, make_box(x=6)) == pytest.approx(2)
    assert separating_axis_gap(a, make_box(x=4)) == 0
    assert separating_axis_gap(a, make_box(x=3)) == 0
    assert separating_axis_gap(a, make_box(y=3, yaw=90)) == 0
    assert separating_axis_gap(a, make_box(y=5, yaw=90)) == pytest.approx(2)


def test_local_offset_and_box_yaw_are_applied():
    a = make_box(yaw=90, ox=2, box_yaw=90)
    assert a['center'] == pytest.approx((0, 2))
    assert a['axes'][0] == pytest.approx((-1, 0))


def test_invalid_extent_is_rejected():
    with pytest.raises(ValueError):
        make_box(ex=0)
