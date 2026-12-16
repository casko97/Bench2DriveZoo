import copy
import pytest

from feedback_pipeline.benchmark_scenario_evolution import compare_replay_scenario_series


SETTINGS = {'control_replay_source_sha256': 'a' * 64}


def inventory(status):
    return {'schema': 'feedback-scenario-tree-inventory-v1', 'same_frame': True,
            'matches_candidate_frame': True, 'truncated': False, 'errors': [],
            'nodes': [{'path': [], 'name': 'scenario', 'type': 'tree', 'status': status,
                       'child_count': 0, 'state_observation': {'status': 'unsupported'}}]}


def series(kind, offset):
    rows = []
    for frame in (100, 110, 120):
        rows.extend([{'kind': kind, 'source_frame': frame, 'frame': frame + offset},
                     {'kind': 'replay_scenario_series', 'source_frame': frame,
                      'frame': frame + offset, 'inventory': inventory('RUNNING')}])
    return rows


def compare(a, b, settings=SETTINGS):
    return compare_replay_scenario_series(a, SETTINGS, b, settings, start=100, end=120, stride=10)


def test_scenario_transition_is_reported_without_claiming_validation():
    a, b = series('replayed_control', 50), series('diagnostic_pdm_control', 70)
    b[3]['inventory']['nodes'][0]['status'] = 'SUCCESS'
    report = compare(a, b)
    assert report['frames_with_observed_differences'] == [110]
    assert report['scenario_state_validated'] is False
    assert report['comparisons'][1]['right_control_kind'] == 'diagnostic_pdm_control'


def test_rejects_missing_sample_wrong_frame_and_wrong_source():
    a, b = series('replayed_control', 50), series('replayed_control', 70)
    with pytest.raises(ValueError, match='missing or unexpected'):
        compare(a, b[:-1])
    bad = copy.deepcopy(b)
    bad[1]['frame'] += 1
    with pytest.raises(ValueError, match='aligned'):
        compare(a, bad)
    with pytest.raises(ValueError, match='same source'):
        compare(a, b, {'control_replay_source_sha256': 'b' * 64})
