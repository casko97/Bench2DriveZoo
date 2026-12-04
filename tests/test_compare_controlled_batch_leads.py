import json
import pytest
from scripts.compare_controlled_batch_leads import compare


def write_case(path, behavior, later_brake):
    path.mkdir()
    (path / 'report.json').write_text(json.dumps({'failure': None, 'lead_behavior': behavior}))
    (path / 'recipe.json').write_text(json.dumps({'commands': [1]}))
    row = {'vehicle': {'location': [0, 0, 0], 'control': {'brake': 0}},
           'lead': {'location': [10, 0, 0]}, 'blocker': {'location': [50, 0, 0]}}
    second = json.loads(json.dumps(row))
    second['vehicle']['control']['brake'] = later_brake
    second['vehicle']['location'][0] = 1 - later_brake
    (path / 'source_samples.json').write_text(json.dumps([row, second]))


def test_lead_comparison_and_initial_mismatch(tmp_path):
    a, b = tmp_path / 'a', tmp_path / 'b'
    write_case(a, 'drive_then_brake', 0)
    write_case(b, 'stationary', 1)
    result = compare(a, b)
    assert result['first_tm_control_difference'] == 2
    assert result['end_follower_separation_m'] == 1
    (b / 'recipe.json').write_text('{}')
    with pytest.raises(ValueError, match='conditions differ'):
        compare(a, b)
