import numpy as np
import pytest
from feedback_pipeline.openloop_camera_calibration import (camera_calibration, carla_transform_matrix,
                                                            predicted_world_transforms, snapshot_world_to_camera)


def camera(**changes):
    result = {'type': 'sensor.camera.rgb', 'width': 1600, 'height': 900, 'fov': 90,
              'x': .8, 'y': .5, 'z': 1.6, 'pitch': 0., 'roll': 0., 'yaw': 0.}
    result.update(changes)
    return result


def test_front_camera_axes_translation_and_intrinsic():
    result = camera_calibration(camera())
    np.testing.assert_allclose(result['cam2ego'], [[0, 0, 1, .8], [-1, 0, 0, -.5],
                                                  [0, -1, 0, 1.6], [0, 0, 0, 1]], atol=1e-12)
    np.testing.assert_allclose(result['intrinsic'], [[800, 0, 800], [0, 800, 450], [0, 0, 1]], atol=1e-12)


def test_rotated_camera_changes_axes():
    result = camera_calibration(camera(yaw=90))
    np.testing.assert_allclose(result['cam2ego'], [[-1, 0, 0, .8], [0, 0, -1, -.5],
                                                  [0, -1, 0, 1.6], [0, 0, 0, 1]], atol=1e-12)


@pytest.mark.parametrize('changes', [{'fov': 180}, {'width': 0}, {'pitch': float('nan')},
                                     {'type': 'sensor.other.imu'}])
def test_invalid_camera_rejected(changes):
    with pytest.raises(ValueError):
        camera_calibration(camera(**changes))


def test_predicted_world_transforms_compose_in_dataset_axes():
    raw = np.eye(4)
    raw[:3, 3] = [-10., -20., -3.]
    result = predicted_world_transforms(camera(yaw=90), raw)
    basis = np.diag([1., -1., 1., 1.])
    expected_ego = basis @ raw @ basis
    np.testing.assert_allclose(result['world2ego'], expected_ego)
    np.testing.assert_allclose(np.asarray(camera_calibration(camera(yaw=90))['cam2ego']) @ result['world2cam'],
                               expected_ego, atol=1e-12)


def test_predicted_world_transforms_reject_nonrigid_pose():
    bad = np.eye(4)
    bad[0, 0] = 2.
    with pytest.raises(ValueError, match='rigid'):
        predicted_world_transforms(camera(), bad)


def test_carla_pose_matrix_maps_vehicle_forward_and_translation():
    pose = carla_transform_matrix({'x': 10., 'y': 20., 'z': 3.}, {'pitch': 0., 'roll': 0., 'yaw': 90.})
    np.testing.assert_allclose(pose @ [1., 0., 0., 1.], [10., 21., 3., 1.], atol=1e-12)
    np.testing.assert_allclose(np.linalg.inv(pose) @ [10., 21., 3., 1.], [1., 0., 0., 1.], atol=1e-12)


def test_snapshot_camera_matches_rigid_mount_in_identity_ego():
    spec = camera(yaw=90)
    predicted = predicted_world_transforms(spec, np.eye(4))['world2cam']
    observed = snapshot_world_to_camera({'x': .8, 'y': .5, 'z': 1.6},
                                        {'pitch': 0., 'roll': 0., 'yaw': 90.})
    np.testing.assert_allclose(observed, predicted, atol=1e-12)
