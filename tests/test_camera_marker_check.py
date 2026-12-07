import numpy as np
import pytest
from feedback_pipeline.camera_marker_check import (analyze, angular_difference_degrees, expected_sensor_location,
                                                   expected_sensor_axes, rotation_axes)


def frame(position):
    result = np.zeros((40, 60, 3), dtype=np.uint8)
    result[5:20, 5 + position * 25:20 + position * 25] = 255
    return result


def test_marker_classifier_identifies_same_frame_and_lagged_observations():
    pattern = [0]*6 + [1]*6 + [0, 1, 1, 0, 1, 0, 0, 1, 0, 1]
    result = analyze([frame(bit) for bit in pattern], pattern)
    assert result['same_frame_matches'] == result['scored_frames']
    delayed = [frame(bit) for bit in pattern[:12] + [pattern[i-1] for i in range(12, len(pattern))]]
    result = analyze(delayed, pattern)
    assert result['lag_comparisons']['-1']['matches'] == result['scored_frames']
    assert result['same_frame_matches'] < result['scored_frames']


def test_marker_classifier_rejects_invisible_marker():
    with pytest.raises(ValueError, match='visible marker'):
        analyze([frame(0) for _ in range(13)], [0]*6 + [1]*6 + [0])


def test_red_marker_mask_rejects_background_only_calibration():
    pattern = [0]*6 + [1]*6 + [0, 1, 0, 1]
    images = []
    for bit in pattern:
        image = np.zeros((40, 60, 3), dtype=np.uint8)
        image[5:20, 5 + bit * 25:20 + bit * 25] = (0, 0, 255)
        images.append(image)
    result = analyze(images, pattern, red_marker_only=True)
    assert result['same_frame_matches'] == result['scored_frames']


def test_expected_sensor_location_composes_yaw_and_rejects_tilt():
    parent = {'location': [1., 2., 3.], 'rotation': [0., 90., 0.]}
    result = expected_sensor_location(parent, {'x': 2., 'y': 1., 'z': 4.})
    assert result == pytest.approx([0., 4., 7.])
    parent['rotation'][0] = 1.
    with pytest.raises(ValueError, match='level'):
        expected_sensor_location(parent, {'x': 2., 'y': 1., 'z': 4.})


def test_sensor_axes_compare_rotations_without_euler_singularity():
    parent = {'location': [0., 0., 0.], 'rotation': [0., 90., 0.]}
    local = {'x': 0., 'y': 0., 'z': 2., 'pitch': -90., 'yaw': 0., 'roll': 0.}
    expected = expected_sensor_axes(parent, local)
    actual = rotation_axes([-90., 90., 0.])
    for observed, desired in zip(actual, expected):
        assert observed == pytest.approx(desired, abs=1e-12)


def test_angular_difference_handles_wraparound():
    assert angular_difference_degrees(179.9, -179.9) == pytest.approx(.2)
