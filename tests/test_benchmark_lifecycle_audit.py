import pytest
from feedback_pipeline.benchmark_lifecycle_audit import audit_lifecycle


def actor(actor_id, type_id='vehicle.example', role='background'):
    return {'id': actor_id, 'type': type_id, 'role': role}


def frame(number, actors, *, end=None, failures=()):
    return {'frame': number, 'offset': number - 10, 'end_frame': number if end is None else end,
            'actors': actors, 'failures': list(failures)}


def test_audit_correlates_ids_without_treating_snapshot_changes_as_lifecycle():
    frames = [frame(10, [actor(1)]), frame(11, [actor(1), actor(2), actor(3)]),
              frame(13, [actor(1), actor(3)], end=14, failures=[{'id': 2}]),
              frame(14, [actor(1), actor(2), actor(3)])]
    records = [{'kind': 'spawn_attempt'}, {'kind': 'spawn_result', 'frame': 10, 'actor_id': 2,
               'actor_type': 'vehicle.example'}, {'kind': 'spawn_result', 'frame': 12, 'actor_id': 4,
               'actor_type': 'vehicle.example'}, {'kind': 'spawn_result', 'frame': 12, 'actor_id': None}]
    report = audit_lifecycle(records, frames, {'scenario': 'route'})
    assert report['replayable_journal'] is False
    assert report['observations']['appearance_events'] == 3
    assert report['observations']['disappearance_events'] == 1
    assert report['observations']['reappearing_actor_ids'] == 1
    assert report['spawn_results']['later_actor_ids_with_matching_result'] == 1
    assert report['spawn_results']['later_actor_ids_without_matching_result'] == 1
    assert report['spawn_results']['successful_ids_not_observed'] == 1
    assert report['spawn_results']['unsuccessful_result_records'] == 1
    assert report['frames']['nonconsecutive_intervals'] == [{'after': 11, 'before': 13}]
    assert report['frames']['racing_snapshots'] == report['frames']['snapshots_with_failures'] == 1
    assert any('do not prove spawn and destruction' in text for text in report['limitations'])


def test_audit_rejects_ambiguous_snapshot_identities():
    with pytest.raises(ValueError, match='duplicate actor id'):
        audit_lifecycle([], [frame(10, [actor(1), actor(1)])], {})
    with pytest.raises(ValueError, match='identity changed'):
        audit_lifecycle([], [frame(10, [actor(1)]), frame(11, [actor(1, 'vehicle.other')])], {})
