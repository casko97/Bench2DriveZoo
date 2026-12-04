from copy import deepcopy
import pytest
from feedback_pipeline.controlled_tm_speed_journal import project_speed_journal


def capture():
    control = {'brake': 1.}
    observed = {'throttle': 0., 'steer': 0., 'brake': 1., 'hand_brake': False,
                'reverse': False, 'manual_gear_shift': False, 'gear': 1}
    def tick(frame, start, end):
        return {'frame_before': frame, 'frame_after': frame + 1, 'operation_start': start, 'operation_end': end,
                'requested_control': control, 'control_batch': {'actor_id': 7, 'requested_control': control,
                    'response_errors': [''], 'frame_before': frame, 'frame_after_response': frame,
                    'tick_return': frame + 1, 'frame_after_tick': frame + 1, 'observed_control': observed}}
    return {'schema': 'controlled-tm-mutation-observations-v2', 'replayable_journal': False,
            'ticks': [tick(10, 0, 0), tick(11, 0, 1)],
            'operations': [{'sequence': 0, 'frame_before': 11, 'frame_after': 11,
                            'operation': 'set_desired_speed', 'label': 'traffic',
                            'arguments': {'speed': 32.5}, 'response': {'returned_none': True}}]}


def test_projects_only_recorded_control_and_speed():
    result = project_speed_journal(capture(), 7)
    assert [row['traffic_desired_speed'] for row in result['frames']] == [None, 32.5]
    assert result['replayable_benchmark_journal'] is False


@pytest.mark.parametrize('bad', ['error_response', 'different_control', 'frame_jump', 'other_operation',
                                  'speed_nan', 'unreferenced', 'wrong_expert', 'void_response'])
def test_rejects_incomplete_or_unsupported_evidence(bad):
    value = deepcopy(capture())
    if bad == 'error_response':
        value['ticks'][1]['control_batch']['response_errors'] = ['error']
    elif bad == 'different_control':
        value['ticks'][1]['control_batch']['observed_control']['brake'] = .5
    elif bad == 'frame_jump':
        value['ticks'][1]['frame_after'] = 13
    elif bad == 'other_operation':
        value['operations'][0]['operation'] = 'set_path'
    elif bad == 'speed_nan':
        value['operations'][0]['arguments']['speed'] = float('nan')
    elif bad == 'unreferenced':
        value['operations'].append(deepcopy(value['operations'][0]))
    elif bad == 'wrong_expert':
        value['ticks'][1]['control_batch']['actor_id'] = 8
    else:
        value['operations'][0]['response'] = {'returned_bool': True}
    with pytest.raises(ValueError):
        project_speed_journal(value, 7)
