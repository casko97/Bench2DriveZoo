import copy

import pytest

from feedback_pipeline.partial_pair_observations import target_observations


def test_target_observations_validate_policy_and_snapshot_alignment():
    state = {'location': [1., 2., 3.], 'rotation': [0., 0., 0.], 'velocity': [4., 0., 0.],
             'angular_velocity': [0., 0., 0.], 'acceleration': [0., 0., 0.]}
    imu = [0.] * 7
    sensor = {'target_frame': 20, 'lidar': {'timestamp': 1.}, 'navigation': {
        'GPS': {'frame': 20, 'timestamp': 1., 'values': [1., 2., 3.]},
        'IMU': {'frame': 20, 'timestamp': 1., 'values': imu}}}
    ego = {'id': 5, 'type': 'vehicle.ego', 'role': 'hero', **copy.deepcopy(state),
           'bounding_box': {'location': [0., 0., 0.], 'extent': [1., 1., 1.], 'rotation': [0., 0., 0.]}}
    actors = {'frame': 20, 'end_frame': 20, 'elapsed_seconds': 1., 'ego_id': 5, 'actors': [ego], 'failures': []}
    decision = {'target_frame': 20, 'imu': imu, 'policy_diagnostic': {'vehicle_inputs': [{'id': 5, 'type': 'vehicle.ego'}]}}
    result = target_observations(sensor, actors, state, decision)
    assert result['sampled_forward_speed_mps'] == 4.
    assert result['actor_states'][0]['npc2world_predicted'][0][3] == 1.
    bad = copy.deepcopy(decision)
    bad['imu'][0] = 2.
    with pytest.raises(ValueError, match='PDM IMU'):
        target_observations(sensor, actors, state, bad)
    bad = copy.deepcopy(actors)
    bad['actors'][0]['location'][0] += 1.
    with pytest.raises(ValueError, match='ego actor'):
        target_observations(sensor, bad, state, decision)


def test_missing_terminal_actor_state_requires_explicit_opt_in():
    sensor = {'target_frame': 20, 'lidar': {'timestamp': 1.}, 'navigation': {
        'GPS': {'frame': 20, 'timestamp': 1., 'values': [1., 2., 3.]},
        'IMU': {'frame': 20, 'timestamp': 1., 'values': [0.] * 7}}}
    with pytest.raises(ValueError, match='actor observations are missing'):
        target_observations(sensor, None, {}, None)
    result = target_observations(sensor, None, {}, None, allow_missing_actors=True)
    assert result['actor_states'] is None and result['sampled_forward_speed_mps'] is None
