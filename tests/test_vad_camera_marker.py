from pathlib import Path
from types import SimpleNamespace
import pytest
from feedback_pipeline.vad_camera_marker import load_vad_cameras, validate_spawned_camera_attributes, NAMES
from feedback_pipeline.controlled_camera_capture import validate_camera_configs


def test_loads_actual_vad_rgb_rig_and_validates_configuration():
    path = Path(__file__).resolve().parents[1] / 'team_code' / 'vad_b2d_agent.py'
    cameras, digest = load_vad_cameras(path)
    assert tuple(cameras) == NAMES and len(digest) == 64
    assert all(camera['width'] == 1600 and camera['height'] == 900 for camera in cameras.values())
    assert cameras['CAM_BACK']['fov'] == 110 and cameras['CAM_FRONT']['pose']['x'] == .8
    assert validate_camera_configs(cameras) == cameras


def test_camera_configs_reject_unsafe_names_and_nonfinite_pose():
    camera = {'pose': {'x': 0., 'y': 0., 'z': 1., 'pitch': 0., 'yaw': 0., 'roll': 0.},
              'width': 1600, 'height': 900, 'fov': 70, 'sensor_tick': 0.0}
    with pytest.raises(ValueError, match='name'):
        validate_camera_configs({'../escape': camera})
    camera['pose']['x'] = float('nan')
    with pytest.raises(ValueError, match='pose'):
        validate_camera_configs({'CAM_FRONT': camera})


def test_spawned_camera_attributes_must_match_requested_rig():
    camera = {'width': 1600, 'height': 900, 'fov': 70, 'sensor_tick': 0.0}
    actor = SimpleNamespace(attributes={'image_size_x': '1600', 'image_size_y': '900', 'fov': '70', 'sensor_tick': '0.0'})
    assert validate_spawned_camera_attributes({'front': actor}, {'front': camera})['front']['fov'] == '70'
    actor.attributes['fov'] = '90'
    with pytest.raises(ValueError, match='differ'):
        validate_spawned_camera_attributes({'front': actor}, {'front': camera})


def test_loads_vad_navigation_specs():
    from feedback_pipeline.vad_camera_marker import load_vad_navigation
    path = Path(__file__).resolve().parents[1] / 'team_code' / 'vad_b2d_agent.py'
    sensors, digest = load_vad_navigation(path)
    assert sensors['GPS']['x'] == sensors['IMU']['x'] == -1.4
    assert sensors['GPS']['sensor_tick'] == .01 and sensors['IMU']['sensor_tick'] == .05
    assert sensors['SPEED']['reading_frequency'] == 20 and len(digest) == 64
