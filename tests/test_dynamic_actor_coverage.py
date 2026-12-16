import pytest
from feedback_pipeline.dynamic_actor_coverage import compare_actor_coverage, validate_annotation_coverage


def trace_actor(ident, x, typ='vehicle.test'):
    return {'id': ident, 'type': typ, 'transform': {'location': [x, 0, 0]}, 'velocity': [1, 0, 0]}


def captured_actor(ident, x, typ='vehicle.test'):
    return {'id': ident, 'type': typ, 'location': {'x': x, 'y': 0, 'z': 0},
            'velocity_mps': {'x': 1, 'y': 0, 'z': 0}}


def test_detects_missing_nearby_actor_without_counting_outside_radius():
    world = {'frame': 1, 'end_frame': 1, 'failures': [], 'ego_id': 1,
             'actors': [trace_actor(1, 0), trace_actor(2, 20), trace_actor(3, 70), trace_actor(4, 101)]}
    recorded = {'ego_state': {'id': 1, 'type': 'vehicle.test'}, 'actor_states': [captured_actor(2, 20)]}
    result = compare_actor_coverage(world, recorded, 100.)
    assert [a['id'] for a in result['matched']] == [2]
    assert [a['id'] for a in result['missing']] == [3]
    assert result['matched'][0]['position_error_m'] == 0


def test_rejects_non_atomic_trace_and_duplicate_window_actors():
    world = {'frame': 1, 'end_frame': 2, 'failures': [], 'ego_id': 1, 'actors': [trace_actor(1, 0)]}
    recorded = {'ego_state': {'id': 1, 'type': 'vehicle.test'}, 'actor_states': []}
    with pytest.raises(ValueError, match='incomplete'):
        compare_actor_coverage(world, recorded, 100.)
    world['end_frame'] = 1
    recorded['actor_states'] = [captured_actor(2, 20), captured_actor(2, 20)]
    with pytest.raises(ValueError, match='duplicate'):
        compare_actor_coverage(world, recorded, 100.)


def test_annotation_gate_rejects_insufficient_or_missing_coverage():
    pair = {'source_trace_sha256': 'trace', 'samples': [{'original_source_frame': 5}]}
    coverage = {'training_ready': False, 'pair_sha256': 'pair', 'source_trace_sha256': 'trace',
                'radius_xy_m': 100., 'samples': [{'frame': 5, 'trace_dynamic_actors': 1,
                    'matched': [{'id': 2}], 'missing': [], 'type_mismatches': []}]}
    assert validate_annotation_coverage(coverage, pair, 'pair')['matched_actor_observations'] == 1
    coverage['radius_xy_m'] = 60.
    with pytest.raises(ValueError, match='incompatible'):
        validate_annotation_coverage(coverage, pair, 'pair')
    coverage['radius_xy_m'] = 100.
    coverage['samples'][0]['missing'].append({'id': 3})
    with pytest.raises(ValueError, match='missing'):
        validate_annotation_coverage(coverage, pair, 'pair')
