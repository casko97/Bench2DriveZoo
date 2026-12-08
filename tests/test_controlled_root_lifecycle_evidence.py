import copy

import pytest

from feedback_pipeline.controlled_root_lifecycle_evidence import validate_root_lifecycle_evidence


def fixture():
    journal = {'schema': 'controlled-tm-lifecycle-speed-prefix-v1', 'initial': ['expert', 'a'],
        'tm_config': {'a': {}, 'b': {}}, 'frames': [
            {'events': [], 'speed_updates': []},
            {'events': [{'action': 'spawn', 'label': 'b'}],
             'speed_updates': [{'label': 'a', 'speed': 10.0}, {'label': 'b', 'speed': 11.0}]},
            {'events': [{'action': 'destroy', 'label': 'a'}], 'speed_updates': [{'label': 'b', 'speed': 12.0}]}]}
    def background(*requests):
        return {'status': 'RUNNING', 'requests': [{'label': label, 'desired_speed': speed, 'road_percentage': 50.0}
                                                  for label, speed in requests],
                'lane_actor_counts': {'lane': len(requests)}}
    rows = [{'tick': 1, 'root_status': 'RUNNING', 'background': None},
            {'tick': 2, 'root_status': 'RUNNING', 'background': background(('a', 10.0), ('b', 11.0))},
            {'tick': 3, 'root_status': 'RUNNING', 'background': background(('b', 12.0))}]
    return journal, rows


def test_root_evidence_tracks_lifecycle_and_recorded_speed_calls():
    journal, rows = fixture()
    assert validate_root_lifecycle_evidence(journal, rows) == {
        'ticks': 3, 'two_actor_ticks': [2], 'final_traffic_labels': ['b'], 'root_running_ticks': 3}


@pytest.mark.parametrize('mutation', ['root', 'missing', 'speed', 'order', 'destroy', 'lane', 'first'])
def test_root_evidence_rejects_unrecorded_or_inconsistent_behavior(mutation):
    journal, rows = copy.deepcopy(fixture())
    if mutation == 'root':
        rows[1]['root_status'] = 'SUCCESS'
    elif mutation == 'missing':
        rows.pop()
    elif mutation == 'speed':
        rows[1]['background']['requests'][0]['desired_speed'] = 1.0
    elif mutation == 'order':
        rows[1]['background']['requests'].reverse()
    elif mutation == 'destroy':
        journal['frames'][2]['events'][0]['label'] = 'missing'
    elif mutation == 'lane':
        rows[1]['background']['lane_actor_counts']['lane'] = 1
    else:
        rows[0]['background'] = rows[1]['background']
    with pytest.raises(ValueError):
        validate_root_lifecycle_evidence(journal, rows)
