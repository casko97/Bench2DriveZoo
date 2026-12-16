"""Convert CARLA camera configuration to Bench2Drive mini camera conventions.

This derives static calibration only. It does not construct an info record or
validate the correspondence between a captured frame and a world pose.
"""
import math
import numpy as np


def carla_transform_matrix(location, rotation_degrees):
    """Return a CARLA local-to-world matrix for a recorded transform."""
    if not isinstance(location, dict) or not isinstance(rotation_degrees, dict):
        raise ValueError('CARLA location and rotation mappings required')
    values = [location.get(key) for key in ('x', 'y', 'z')] + [
        rotation_degrees.get(key) for key in ('pitch', 'roll', 'yaw')]
    if any(type(value) not in (int, float) or not math.isfinite(value) for value in values):
        raise ValueError('invalid CARLA transform')
    x, y, z, pitch, roll, yaw = values
    cp, sp = math.cos(math.radians(pitch)), math.sin(math.radians(pitch))
    cr, sr = math.cos(math.radians(roll)), math.sin(math.radians(roll))
    cy, sy = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    return np.array([[cp*cy, cy*sp*sr-sy*cr, -cy*sp*cr-sy*sr, x],
                     [cp*sy, sy*sp*sr+cy*cr, -sy*sp*cr+cy*sr, y],
                     [sp, -cp*sr, cp*cr, z], [0., 0., 0., 1.]])


def camera_calibration(spec):
    if not isinstance(spec, dict) or spec.get('type') != 'sensor.camera.rgb':
        raise ValueError('RGB camera configuration required')
    width, height, fov = spec.get('width'), spec.get('height'), spec.get('fov')
    if (type(width) is not int or type(height) is not int or width <= 0 or height <= 0 or
            type(fov) not in (int, float) or not math.isfinite(fov) or not 0 < fov < 180):
        raise ValueError('invalid camera dimensions or field of view')
    values = [spec.get(key) for key in ('x', 'y', 'z', 'pitch', 'roll', 'yaw')]
    if any(type(value) not in (int, float) or not math.isfinite(value) for value in values):
        raise ValueError('invalid camera pose')
    sensor_to_carla_ego = carla_transform_matrix(
        {key: spec[key] for key in ('x', 'y', 'z')}, {key: spec[key] for key in ('pitch', 'roll', 'yaw')})
    carla_ego_to_dataset_ego = np.diag([1., -1., 1., 1.])
    camera_to_carla_sensor = np.array([[0., 0., 1., 0.], [1., 0., 0., 0.],
                                        [0., -1., 0., 0.], [0., 0., 0., 1.]])
    cam2ego = carla_ego_to_dataset_ego @ sensor_to_carla_ego @ camera_to_carla_sensor
    focal = width / (2. * math.tan(math.radians(fov) / 2.))
    intrinsic = np.array([[focal, 0., width/2.], [0., focal, height/2.], [0., 0., 1.]])
    return {'cam2ego': cam2ego.tolist(), 'intrinsic': intrinsic.tolist(),
            'scope': 'static calibration only; world2cam and dataset acceptance are not provided'}


def predicted_world_transforms(spec, carla_world2ego):
    """Predict mini-convention transforms from an ego pose and rigid camera mount.

    The resulting world2cam is not a measured camera pose; callers must
    establish that their pose and image share the same simulator frame.
    """
    matrix = np.asarray(carla_world2ego, dtype=np.float64)
    if (matrix.shape != (4, 4) or not np.isfinite(matrix).all() or
            not np.allclose(matrix[3], [0., 0., 0., 1.], atol=1e-8, rtol=0)):
        raise ValueError('invalid CARLA world2ego matrix')
    rotation = matrix[:3, :3]
    if not np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-5, rtol=0) or not np.isclose(
            np.linalg.det(rotation), 1., atol=1e-5, rtol=0):
        raise ValueError('CARLA world2ego rotation must be rigid')
    basis = np.diag([1., -1., 1., 1.])
    world2ego = basis @ matrix @ basis
    camera = np.asarray(camera_calibration(spec)['cam2ego'])
    world2cam = np.linalg.solve(camera, world2ego)
    return {'world2ego': world2ego.tolist(), 'world2cam': world2cam.tolist(),
            'scope': 'predicted rigid-mount transforms; not a measured per-frame camera pose'}


def snapshot_world_to_camera(location, rotation_degrees):
    """Convert a camera actor snapshot transform to mini world2cam axes."""
    carla_camera_to_world = carla_transform_matrix(location, rotation_degrees)
    world_basis = np.diag([1., -1., 1., 1.])
    optical_to_carla = np.array([[0., 0., 1., 0.], [1., 0., 0., 0.],
                                 [0., -1., 0., 0.], [0., 0., 0., 1.]])
    return (np.linalg.inv(optical_to_carla) @ np.linalg.inv(carla_camera_to_world) @ world_basis).tolist()
