import copy
import pytest
from feedback_pipeline.benchmark_replay_background_compare import compare_replay_background


def data():
    source = [{'kind': 'background_speed_begin', 'call_id': 0, 'frame': 10, 'sequence': 0,
               'state': {'actors': [{'source_actor_id': 7, 'percentage': 50}]}, 'source_sha256': 'x'},
              {'kind': 'background_speed_end', 'call_id': 0, 'frame': 10, 'sequence': 1, 'method_error': None},
              {'kind': 'background_tm_begin', 'call_id': 1, 'frame': 10, 'sequence': 2,
               'method': 'set_speed', 'args': [{'actor_id': 7}, 20], 'kwargs': {}},
              {'kind': 'background_tm_end', 'call_id': 1, 'frame': 10, 'sequence': 3,
               'result': None, 'method_error': None}]
    target = copy.deepcopy(source)
    for row in target: row['frame'] = 20
    target.append({'kind': 'replayed_control', 'frame': 20, 'source_frame': 10})
    audit = {'control_stream_complete': True, 'control_errors': [], 'planned_controls': 1,
             'same_id_actor_observations': {'pairs': 2, 'frames_with_different_id_sets': 0,
                                             'id_type_role_mismatches': 0, 'read_failures': 0}}
    return source, target, audit


def test_matches_observed_background_calls_without_claiming_scenario_validation():
    source, target, audit = data()
    result = compare_replay_background(source, target, audit)
    assert result['streams']['background_speed']['differing_frames'] == 0
    assert result['streams']['background_tm']['differing_frames'] == 0
    assert not result['scenario_state_validated']
    target[0]['state']['actors'][0]['percentage'] = 90
    result = compare_replay_background(source, target, audit)
    assert result['streams']['background_speed']['first_difference']['offset'] == 0


def test_rejects_unpaired_calls_or_unverified_actor_assumptions():
    source, target, audit = data()
    target.pop(1)
    with pytest.raises(ValueError, match='unpaired'):
        compare_replay_background(source, target, audit)
    source, target, audit = data()
    audit['same_id_actor_observations']['frames_with_different_id_sets'] = 1
    with pytest.raises(ValueError, match='same-ID'):
        compare_replay_background(source, target, audit)
