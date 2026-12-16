import json

import pytest

from feedback_pipeline.tm_decision_compare import BOOLEAN_FIELDS, NUMBER_FIELDS, compare_decisions, read_decisions


def decision(frame, ident):
    row = {'frame': frame, 'actor_id': ident}
    row.update({name: False for name in BOOLEAN_FIELDS})
    row.update({name: 0. for name in NUMBER_FIELDS})
    return row


def test_compares_mapped_frames_and_reports_ambiguous_decisions():
    source = [decision(100, 1), decision(101, 1)]
    target = [decision(500, 7), decision(501, 7), decision(501, 7)]
    target[0]['collision_hazard'] = True
    target[0]['brake'] = .7
    report = compare_decisions(source, target, 100, 500, {1: 7}, [0, 1])
    assert report['comparisons'][0]['different_flags'] == ['collision_hazard']
    assert report['comparisons'][0]['numerical_differences']['brake'] == pytest.approx(.7)
    assert report['unavailable'][0]['target_records'] == 2
    assert report['training_ready'] is False


def test_reader_rejects_missing_required_field(tmp_path):
    row = decision(1, 2)
    row.pop('throttle')
    path = tmp_path / 'trace.jsonl'
    path.write_text(json.dumps(row) + '\n')
    with pytest.raises(ValueError, match='invalid'):
        read_decisions(path)


def test_comparison_rejects_ambiguous_actor_mapping():
    with pytest.raises(ValueError, match='mapping'):
        compare_decisions([], [], 10, 20, {1: 5, 2: 5}, [0])


def test_collision_actor_uses_explicit_reference_mapping():
    source, target = decision(10, 1), decision(20, 7)
    source['collision_actor_id'], target['collision_actor_id'] = 2, 8
    result = compare_decisions([source], [target], 10, 20, {1: 7}, [0], reference_mapping={1: 7, 2: 8})
    assert result['comparisons'][0]['mapped_collision_actor_matches'] is True
    result = compare_decisions([source], [target], 10, 20, {1: 7}, [0])
    assert result['comparisons'][0]['mapped_collision_actor_matches'] is None
