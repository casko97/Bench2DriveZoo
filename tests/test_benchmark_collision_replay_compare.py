import pytest

from feedback_pipeline.benchmark_collision_replay_compare import compare_collision_events


def event(frame, x=1., kind='COLLISION_STATIC'):
    return {'frame': frame, 'change': 'created', 'type': kind,
            'details': {'other_actor': {'id': 0, 'type_id': 'static.static'},
                        'location': {'x': x, 'y': 2., 'z': 3.}}}


def test_collision_frame_mapping_and_location():
    markers = [{'source_frame': 20, 'frame': 100}, {'source_frame': 21, 'frame': 101}]
    assert compare_collision_events([event(21)], [event(101, 1.05)], markers)['observed_collisions_match']
    assert not compare_collision_events([event(21)], [event(100)], markers)['observed_collisions_match']
    assert not compare_collision_events([event(21)], [event(101, 1.2)], markers)['observed_collisions_match']
    assert not compare_collision_events([event(21)], [], markers)['observed_collisions_match']


def test_invalid_or_nonconsecutive_mapping_rejected():
    with pytest.raises(ValueError):
        compare_collision_events([], [], [{'source_frame': 1, 'frame': 10}, {'source_frame': 2, 'frame': 12}])
    with pytest.raises(ValueError):
        compare_collision_events([], [], [{'source_frame': 1, 'frame': 10}, {'source_frame': 2, 'frame': 10}])


def test_malformed_collision_is_not_silently_ignored():
    with pytest.raises(ValueError):
        compare_collision_events([{'type': 'COLLISION_STATIC'}], [], [{'source_frame': 1, 'frame': 2}])
