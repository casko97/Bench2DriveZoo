from copy import deepcopy
import pytest
from feedback_pipeline.controlled_tm_lifecycle_speed_journal import project_lifecycle_speed


def fixture():
    operations = [
        {'sequence': 0, 'frame_before': 10, 'frame_after': 10, 'operation': 'spawn', 'label': 'new',
         'arguments': {'spec': {}}, 'response': {'actor_id': 9, 'actor_type': 'vehicle.test'}},
        {'sequence': 1, 'frame_before': 10, 'frame_after': 10, 'operation': 'set_desired_speed', 'label': 'new',
         'arguments': {'actor_id': 9, 'speed': 30}, 'response': {'returned_none': True}},
        {'sequence': 2, 'frame_before': 11, 'frame_after': 11, 'operation': 'destroy', 'label': 'old',
         'arguments': {'actor_id': 2}, 'response': {'returned_bool': True}},
        {'sequence': 3, 'frame_before': 11, 'frame_after': 11, 'operation': 'set_desired_speed', 'label': 'new',
         'arguments': {'actor_id': 9, 'speed': 31}, 'response': {'returned_none': True}}]
    capture = {'schema': 'controlled-tm-mutation-observations-v2', 'replayable_journal': False,
               'operations': operations, 'ticks': [{'frame_before': 10, 'operation_start': 0, 'operation_end': 2},
                                                    {'frame_before': 11, 'operation_start': 2, 'operation_end': 4}]}
    def derive(filtered, actors, initial, initial_ids, config, port):
        assert [x['operation'] for x in filtered['operations']] == ['spawn', 'destroy']
        assert [x['sequence'] for x in filtered['operations']] == [0, 1]
        assert [(x['operation_start'], x['operation_end']) for x in filtered['ticks']] == [(0, 1), (1, 2)]
        return {'actors': actors, 'initial': initial, 'tm_config': config,
                'frames': [{'events': [{'action': 'spawn', 'label': 'new'}], 'control': {'brake': 1}},
                           {'events': [{'action': 'destroy', 'label': 'old'}], 'control': {'brake': 1}}]}
    return capture, derive


def run(value, derive):
    return project_lifecycle_speed(value, [], ['expert', 'old'], {'expert': 1, 'old': 2},
                                   {'old': {}, 'new': {}}, 8600, derive)


def test_combines_validated_lifecycle_and_speed_calls_in_tick_order():
    value, derive = fixture()
    result = run(value, derive)
    assert result['frames'][0]['events'] == [{'action': 'spawn', 'label': 'new'}]
    assert result['frames'][0]['speed_updates'] == [{'label': 'new', 'speed': 30}]
    assert result['frames'][1]['speed_updates'] == [{'label': 'new', 'speed': 31}]
    assert result['replayable_benchmark_journal'] is False


@pytest.mark.parametrize('bad', ['wrong_actor', 'bad_speed', 'frame_advanced', 'false_response', 'order', 'duplicate'])
def test_rejects_bad_speed_or_operation_evidence(bad):
    value, derive = fixture()
    value = deepcopy(value)
    if bad == 'wrong_actor':
        value['operations'][1]['arguments']['actor_id'] = 999
    elif bad == 'bad_speed':
        value['operations'][1]['arguments']['speed'] = float('nan')
    elif bad == 'frame_advanced':
        value['operations'][1]['frame_after'] += 1
    elif bad == 'false_response':
        value['operations'][1]['response'] = {'returned_bool': False}
    elif bad == 'order':
        value['operations'][0], value['operations'][1] = value['operations'][1], value['operations'][0]
        value['operations'][0]['sequence'], value['operations'][1]['sequence'] = 0, 1
    else:
        row = deepcopy(value['operations'][1])
        row['sequence'] = 2
        value['operations'].insert(2, row)
        for i in range(3, len(value['operations'])):
            value['operations'][i]['sequence'] = i
        value['ticks'][0]['operation_end'] = 3
        value['ticks'][1]['operation_start'] = 3
        value['ticks'][1]['operation_end'] = 5
    with pytest.raises(ValueError):
        run(value, derive)
