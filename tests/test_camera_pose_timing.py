import numpy as np
import pytest

from feedback_pipeline.openloop_camera_calibration import carla_transform_matrix
from scripts.audit_partial_pair_camera_pose_timing import pose_error
from scripts.export_partial_pair_camera_transforms import matrices


def test_camera_transform_matches_rigid_mount_and_detects_one_tick_displacement():
    spec = {'type': 'sensor.camera.rgb', 'width': 1600, 'height': 900, 'fov': 70,
            'x': .8, 'y': 0., 'z': 1.6, 'pitch': 0., 'yaw': 0., 'roll': 0.}
    ego = {'location': [20., 30., 0.], 'rotation': [0., 0., 0.]}
    camera = {'location': [20.8, 30., 1.6], 'rotation': [0., 0., 0.]}
    value = matrices(spec, ego, camera)
    assert value['max_abs_world2cam_matrix_difference'] == pytest.approx(0., abs=1e-10)
    original = carla_transform_matrix({'x': 20.8, 'y': 30., 'z': 1.6}, {'pitch': 0., 'yaw': 0., 'roll': 0.})
    later = original.copy()
    later[0, 3] += .5
    error = pose_error(original, later)
    assert error['position_m'] == pytest.approx(.5)
    assert error['rotation_deg'] == pytest.approx(0.)
    assert np.isfinite(value['world2cam']).all()
