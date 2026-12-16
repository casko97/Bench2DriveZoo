from feedback_pipeline.recorded_scene_compare import compare_sample


def actor(ident, x):
    return {'id': ident, 'type': 'vehicle.test', 'location': [x, 0, 0], 'velocity': [0, 0, 0]}


def test_ambiguous_new_actors_are_not_guessed_and_mapping_persists():
    mapping = {1: 11}
    result = compare_sample([actor(1, 0), actor(2, 10)],
                            [actor(11, 0), actor(12, 9.5), actor(13, 10.5)], mapping)
    assert result['unmatched_source'] == [2] and result['unmatched_target'] == [12, 13]
    assert mapping == {1: 11}
    result = compare_sample([actor(1, 0), actor(2, 10)], [actor(11, 0), actor(12, 10)], mapping)
    assert mapping == {1: 11, 2: 12} and not result['unmatched_source']
    result = compare_sample([actor(2, 20)], [actor(12, 21)], mapping)
    assert result['pairs'][0]['position_m'] == 1


def test_compares_wrapped_orientation_and_motion():
    source, target = actor(1, 0), actor(11, 0)
    source.update(rotation=[0, 179, 0], angular_velocity=[0, 0, 1], acceleration=[0, 1, 0])
    target.update(rotation=[0, -179, 0], angular_velocity=[0, 0, 2], acceleration=[0, 3, 0])
    pair = compare_sample([source], [target], {1: 11})['pairs'][0]
    assert pair['rotation_deg'] == 2
    assert pair['angular_velocity_degps'] == 1
    assert pair['acceleration_mps2'] == 2


def test_new_actor_matching_respects_role():
    source, target = actor(1, 0), actor(11, 0)
    source['role'], target['role'] = 'background', 'other'
    result = compare_sample([source], [target], {})
    assert result['unmatched_source'] == [1]
    assert result['unmatched_target'] == [11]
