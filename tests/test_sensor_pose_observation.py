from types import SimpleNamespace
from feedback_pipeline.sensor_pose_observation import observe_camera_snapshot_poses


def test_observes_only_matching_registered_camera_snapshot():
    transform = SimpleNamespace(location=SimpleNamespace(x=1., y=2., z=3.),
                                rotation=SimpleNamespace(pitch=4., yaw=5., roll=6.))
    snapshot = SimpleNamespace(frame=42, find=lambda actor_id: SimpleNamespace(get_transform=lambda: transform)
                               if actor_id == 7 else None)
    sensors = {'CAM_FRONT': SimpleNamespace(id=7, type_id='sensor.camera.rgb'),
               'CAM_BACK': SimpleNamespace(id=8, type_id='sensor.camera.rgb')}
    inputs = {'CAM_FRONT': (42, object()), 'CAM_BACK': (42, object()), 'CAM_FRONT_LEFT': (41, object())}
    result = observe_camera_snapshot_poses(snapshot, inputs, sensors, list(inputs))
    assert result['CAM_FRONT']['status'] == 'observed_snapshot'
    assert result['CAM_FRONT']['location'] == {'x': 1., 'y': 2., 'z': 3.}
    assert result['CAM_FRONT']['rotation_degrees']['yaw'] == 5.
    assert result['CAM_BACK']['reason'] == 'camera_actor_missing_from_snapshot'
    assert result['CAM_FRONT_LEFT']['reason'] == 'image_absent_or_frame_mismatch'


def test_missing_or_wrong_type_registration_is_not_a_pose():
    snapshot = SimpleNamespace(frame=42, find=lambda _: None)
    inputs = {'CAM_FRONT': (42, object())}
    for objects in (None, {}, {'CAM_FRONT': SimpleNamespace(id=1, type_id='sensor.other.imu')}):
        result = observe_camera_snapshot_poses(snapshot, inputs, objects, ['CAM_FRONT'])
        assert result['CAM_FRONT']['status'] == 'unavailable'
        assert result['CAM_FRONT']['reason'] == 'registered_camera_actor_unavailable'
