import copy
import hashlib
import numpy as np
import pytest
from feedback_pipeline.benchmark_common_start import CAMERAS, DEFAULT_TOLERANCES, compare_common_start
from feedback_pipeline.benchmark_trace import WEATHER_FIELDS


def evidence():
    def actor(actor_id, x):
        return {'id': actor_id, 'type': 'vehicle.test', 'transform': {'location': [x, 0., 0.],
                'rotation': [0., 179.9, 0.]}, 'velocity': [1., 0., 0.], 'angular_velocity': [0., 0., 0.]}
    def light(light_id):
        return {'id': light_id, 'type': 'traffic.traffic_light', 'transform': {'location': [1., 0., 0.]},
                'state': 'Green', 'frozen': False, 'elapsed': 1.}
    source = {'frame': 10, 'end_frame': 10, 'ego_id': 1, 'actors': [actor(1, 0.), actor(2, 5.)],
              'traffic_lights': [light(3)], 'failures': []}
    target = {'frame': 20, 'end_frame': 20, 'ego_id': 11, 'actors': [actor(11, 0.), actor(12, 5.)],
              'traffic_lights': [light(13)], 'failures': []}
    source['weather'] = {key: 0. for key in WEATHER_FIELDS}
    target['weather'] = {key: 0. for key in WEATHER_FIELDS}
    control = {'steer': 0., 'throttle': 0., 'brake': 0., 'gear': 0,
               'reverse': False, 'hand_brake': False, 'manual_gear_shift': False}
    source['actors'][0]['observed_control'] = copy.deepcopy(control)
    target['actors'][0]['observed_control'] = copy.deepcopy(control)
    def observation(frame):
        sensors = {name: {'frame': frame, 'shape': [1, 1, 4], 'dtype': 'uint8', 'sha256': 'a' * 64}
                   for name in CAMERAS}
        sensors.update(GPS={'frame': frame, 'value': [1., 2., 3.]},
                       IMU={'frame': frame, 'value': [0., 0., 0.]},
                       SPEED={'frame': frame, 'value': {'speed': 1.}})
        return {'frame': frame, 'sensors': sensors}
    return source, target, observation(10), observation(20), {1: 11, 2: 12}, {3: 13}


def test_checks_mapped_states_sensors_and_scenario_gate():
    args = evidence()
    result = compare_common_start(*args)
    assert result['status'] == 'rejected' and 'scenario state has not been validated' in result['reasons']
    accepted = compare_common_start(*args, scenario_state_validated=True)
    assert accepted['status'] == 'accepted'
    args[1]['actors'][1]['transform']['rotation'][1] = -179.9
    assert compare_common_start(*args, scenario_state_validated=True)['status'] == 'accepted'


def test_rejects_mismatch_missing_evidence_and_unexpected_actors():
    args = evidence()
    args[1]['actors'][1]['transform']['location'][0] += 1
    args[3]['sensors']['CAM_FRONT']['sha256'] = 'b' * 64
    args[1]['traffic_lights'][0]['state'] = 'Red'
    args[1]['actors'].append(copy.deepcopy(args[1]['actors'][1]))
    args[1]['actors'][-1]['id'] = 99
    result = compare_common_start(*args, scenario_state_validated=True)
    assert result['status'] == 'rejected'
    assert any('actor 2 differs' in x for x in result['reasons'])
    assert any('unexpected nearby target actor 99' in x for x in result['reasons'])
    assert any('sensor CAM_FRONT' in x for x in result['reasons'])
    assert any('traffic light 3' in x for x in result['reasons'])


def test_rejects_ambiguous_mappings_and_unsynchronized_observation():
    args = evidence()
    args[4][2] = 11
    with pytest.raises(ValueError, match='one-to-one'):
        compare_common_start(*args)
    args = evidence()
    args[3]['frame'] += 1
    assert 'policy observation does not match world frame' in compare_common_start(*args)['reasons']


def test_rejects_missing_frame_failure_metadata_and_ego_control():
    args = evidence()
    del args[1]['failures']
    del args[1]['actors'][0]['observed_control']
    result = compare_common_start(*args, scenario_state_validated=True)
    assert result['status'] == 'rejected'
    assert any('omitted actor read failures' in reason for reason in result['reasons'])
    assert any('ego observed control' in reason for reason in result['reasons'])


def test_rejects_missing_or_different_weather():
    args = evidence()
    del args[1]['weather']
    assert 'weather is missing or different' in compare_common_start(*args, scenario_state_validated=True)['reasons']
    args = evidence()
    args[1]['weather']['cloudiness'] = 1.
    assert 'weather is missing or different' in compare_common_start(*args, scenario_state_validated=True)['reasons']
    limits = dict(DEFAULT_TOLERANCES, weather=1.)
    assert compare_common_start(*args, scenario_state_validated=True, tolerances=limits)['status'] == 'accepted'


def test_verified_pixels_allow_small_changes_but_reject_local_change_and_bad_binding():
    args = evidence()
    images = {}
    for name in CAMERAS:
        a = np.zeros((16, 16, 4), dtype=np.uint8)
        b = a.copy()
        b[:, :, :3] = 1
        for obs, image in ((args[2], a), (args[3], b)):
            obs['sensors'][name].update(shape=list(image.shape), sha256=hashlib.sha256(image.tobytes()).hexdigest())
        images[name] = (a, b)
    result = compare_common_start(*args, scenario_state_validated=True, camera_images=images,
                                  camera_mean_limit=1, camera_tile_limit=1)
    assert result['status'] == 'accepted'
    assert result['camera_pixel_comparison']['CAM_FRONT']['mean_absolute_bgr'] == 1
    images['CAM_FRONT'][1][:2, :2, :3] = 100
    args[3]['sensors']['CAM_FRONT']['sha256'] = hashlib.sha256(images['CAM_FRONT'][1].tobytes()).hexdigest()
    result = compare_common_start(*args, scenario_state_validated=True, camera_images=images,
                                  camera_mean_limit=3, camera_tile_limit=10)
    assert result['status'] == 'rejected'
    assert result['camera_pixel_comparison']['CAM_FRONT']['maximum_tile_mean_absolute_bgr'] == 100
    images['CAM_FRONT'][1][0, 0, 0] = 0
    with pytest.raises(ValueError, match='pixels do not match trace'):
        compare_common_start(*args, camera_images=images, camera_mean_limit=3, camera_tile_limit=10)
    with pytest.raises(ValueError, match='camera limits require images'):
        compare_common_start(*args, camera_mean_limit=3, camera_tile_limit=10)
