import pytest

from feedback_pipeline.paired_actor_motion import compare_motion


def actor(ident, x, yaw=0):
    return {'id': ident, 'type': 'vehicle.test', 'role': 'background',
            'location': [x, 0, 0], 'rotation': [0, yaw, 0],
            'velocity': [0, 0, 0], 'angular_velocity': [0, 0, 0], 'acceleration': [0, 0, 0]}


def source_actor(ident, x, yaw=0):
    result = actor(ident, x, yaw)
    result['transform'] = {'location': result.pop('location'), 'rotation': result.pop('rotation')}
    return result


def test_motion_reports_actual_distance_rotation_and_unmatched_actors():
    source = {'ego_id': 1, 'actors': [source_actor(2, 1, 179), source_actor(3, 5)]}
    target = {'ego_id': 10, 'actors': [actor(20, 2, -179), actor(40, 5)]}
    result = compare_motion(source, target, {2: 20})
    assert result['matched'][0]['position_m'] == 1
    assert result['matched'][0]['rotation_deg'] == 2
    assert result['unmatched_source'] == [3]
    assert result['unmatched_target'] == [40]


def test_motion_rejects_bad_identity_mapping():
    source = {'ego_id': 1, 'actors': [source_actor(2, 1)]}
    target = {'ego_id': 10, 'actors': [actor(20, 1)]}
    with pytest.raises(ValueError, match='one-to-one'):
        compare_motion(source, target, {2: 20, 3: 20})
    target['actors'][0]['role'] = 'other'
    with pytest.raises(ValueError, match='type or role'):
        compare_motion(source, target, {2: 20})
