import json
import pytest
from scripts.compare_batch_road_responses import compare


def write_case(path, behavior, later_brake):
    path.mkdir()
    row = {'batch_aux': {'state': {'location': [0, 0, 0], 'control': {'brake': 0}},
                         'ego_center_distance_m': 5}}
    second = json.loads(json.dumps(row))
    second['batch_aux']['state']['control']['brake'] = later_brake
    second['batch_aux']['state']['location'][0] = 1 - later_brake
    report = {'failure': None, 'batch_road_reactive': True, 'continuation_expert_behavior': behavior,
              'prefix_first_difference': None, 'suffix_summary': {'exact': True},
              'source_prefix': [{'frame': 'same'}], 'source_suffix': [row, second]}
    (path / 'report.json').write_text(json.dumps(report))
    (path / 'projected_journal.json').write_text(json.dumps({'frames': [1]}))
    return report


def test_response_comparison_requires_matching_prefix_and_replay(tmp_path):
    moving, stopped = tmp_path / 'moving', tmp_path / 'stopped'
    write_case(moving, 'moving', 0)
    report = write_case(stopped, 'stationary', 1)
    result = compare(moving, stopped)
    assert result['first_batch_aux_control_difference'] == 2
    assert result['final_aux_separation_m'] == 1
    report['source_prefix'] = [{'frame': 'different'}]
    (stopped / 'report.json').write_text(json.dumps(report))
    with pytest.raises(ValueError, match='prefix'):
        compare(moving, stopped)
    report['source_prefix'] = [{'frame': 'same'}]
    report['suffix_summary']['exact'] = False
    (stopped / 'report.json').write_text(json.dumps(report))
    with pytest.raises(ValueError, match='replay'):
        compare(moving, stopped)
