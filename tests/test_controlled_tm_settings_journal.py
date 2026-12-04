from copy import deepcopy
import pytest
from feedback_pipeline.controlled_tm_settings_journal import project_lifecycle_settings_speed


def fixture():
    ops = [
        {'operation': 'update_vehicle_lights', 'label': 'traffic', 'arguments': {'actor_id': 2, 'enabled': True}},
        {'operation': 'vehicle_lane_offset', 'label': 'traffic', 'arguments': {'actor_id': 2, 'offset': .1}},
        {'operation': 'set_desired_speed', 'label': 'traffic', 'arguments': {'actor_id': 2, 'speed': 30.}},
    ]
    for i, op in enumerate(ops):
        op.update(sequence=i, frame_before=10, frame_after=10, response={'returned_none': True})
    capture = {'schema': 'controlled-tm-mutation-observations-v2', 'replayable_journal': False,
               'operations': ops, 'ticks': [{'frame_before': 10, 'operation_start': 0, 'operation_end': 3}]}
    def derive(filtered, actors, initial, initial_ids, config, port):
        assert filtered['operations'] == []
        assert filtered['ticks'][0]['operation_start'] == filtered['ticks'][0]['operation_end'] == 0
        return {'actors': actors, 'initial': initial, 'tm_config': config,
                'frames': [{'events': [], 'control': {'brake': 1}}]}
    return capture, derive


def run(value, derive):
    return project_lifecycle_settings_speed(value, [], ['expert', 'traffic'], {'expert': 1, 'traffic': 2},
                                            {'traffic': {}}, 8600, derive)


def test_projects_settings_and_speed_in_controlled_order():
    value, derive = fixture()
    frame = run(value, derive)['frames'][0]
    assert frame['tm_settings'] == [{'label': 'traffic', 'operation': 'update_vehicle_lights', 'value': True},
                                    {'label': 'traffic', 'operation': 'vehicle_lane_offset', 'value': .1}]
    assert frame['speed_updates'] == [{'label': 'traffic', 'speed': 30.}]


@pytest.mark.parametrize('bad', ['actor', 'bool', 'range', 'response', 'after_speed', 'duplicate'])
def test_rejects_bad_settings(bad):
    value, derive = fixture()
    value = deepcopy(value)
    if bad == 'actor':
        value['operations'][0]['arguments']['actor_id'] = 999
    elif bad == 'bool':
        value['operations'][0]['arguments']['enabled'] = 1
    elif bad == 'range':
        value['operations'][1]['arguments']['offset'] = float('inf')
    elif bad == 'response':
        value['operations'][0]['response'] = {'returned_bool': False}
    elif bad == 'after_speed':
        value['operations'][1], value['operations'][2] = value['operations'][2], value['operations'][1]
        value['operations'][1]['sequence'], value['operations'][2]['sequence'] = 1, 2
    else:
        value['operations'].insert(1, deepcopy(value['operations'][0]))
        for i, row in enumerate(value['operations']):
            row['sequence'] = i
        value['ticks'][0]['operation_end'] = 4
    with pytest.raises(ValueError):
        run(value, derive)
