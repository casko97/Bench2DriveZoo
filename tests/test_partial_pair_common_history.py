import pytest

from feedback_pipeline.partial_pair_common_history import compare_sample


def source_actor(ident, x, yaw=0):
    return {'id': ident, 'type': 'vehicle.test', 'location': {'x': x, 'y': 0, 'z': 0},
            'rotation_degrees': {'pitch': 0, 'yaw': yaw, 'roll': 0},
            'velocity_mps': {'x': 0, 'y': 0, 'z': 0},
            'angular_velocity_degps': {'x': 0, 'y': 0, 'z': 0},
            'acceleration_mps2': {'x': 0, 'y': 0, 'z': 0}}


def target_actor(ident, x, yaw=0):
    return {'id': ident, 'type': 'vehicle.test', 'location': [x, 0, 0], 'rotation': [0, yaw, 0],
            'velocity': [0, 0, 0], 'angular_velocity': [0, 0, 0], 'acceleration': [0, 0, 0]}


def test_common_history_detects_mismatches_and_unmapped_nearby_actors():
    sample = {'relative_time_seconds': 0, 'original_source_frame': 20,
              'original': {'ego_state': source_actor(1, 0), 'actor_states': [source_actor(2, 4, 179)]},
              'reconstructed': {'ego_state': target_actor(10, 0),
                                'actor_states': [target_actor(10, 0), target_actor(20, 5, -179),
                                                 target_actor(30, 7), target_actor(40, 100)],
                                'mapped_actors': [{'source_id': 2, 'target_id': 20}]}}
    result = compare_sample(sample, 60, 10)
    assert result['actors'][0]['position_m'] == 1
    assert result['actors'][0]['rotation_deg'] == 2
    assert result['unmatched_source'] == []
    assert result['unmatched_target'] == [30]
    sample['reconstructed']['mapped_actors'] = []
    assert compare_sample(sample, 60, 10)['unmatched_source'] == [2]
    sample['reconstructed']['mapped_actors'] = [{'source_id': 2, 'target_id': 20},
                                               {'source_id': 3, 'target_id': 20}]
    with pytest.raises(ValueError, match='ambiguous'):
        compare_sample(sample, 60, 10)
