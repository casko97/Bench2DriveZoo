from copy import deepcopy
import pytest
from feedback_pipeline.controlled_batch_replay import project, attribute_text


def limited(items):
    return {'items': items, 'count': len(items), 'truncated': False}


def observed():
    attribute = {'id': 'role_name', 'type': 'String', 'value': 'background', 'is_modifiable': True}
    blueprint = {'id': 'vehicle.test', 'attributes': limited([attribute]),
                 'autopilot': False, 'traffic_manager_port': 8000}
    command = {'type': 'SpawnActor', 'transform': {'location': [1., 2., 3.], 'rotation': [0., 0., 0.]}}
    begin = {'kind': 'provider_batch_fix_begin', 'call_id': 1, 'parent_call_id': 2, 'thread_id': 3,
             'tick': False, 'commands': limited([command, deepcopy(command)]),
             'blueprint_details': limited([blueprint, deepcopy(blueprint)])}
    end = {'kind': 'provider_batch_fix_end', 'call_id': 1, 'parent_call_id': 2, 'thread_id': 3,
           'method_error': None, 'responses': limited([{'actor_id': 0, 'error': 'blocked'},
                                                      {'actor_id': 12, 'error': ''}]),
           'returned_actors': limited([{'id': 12}]),
           'completed_registrations': limited([{'actor_id': 12, 'command_index': 1}])}
    return begin, end


def test_projection_maps_partial_response_and_copies_inputs():
    begin, end = observed()
    result = project(begin, end)
    assert [row['expected_error'] for row in result['commands']] == ['blocked', '']
    begin['blueprint_details']['items'][1]['id'] = 'changed'
    assert result['commands'][1]['blueprint']['id'] == 'vehicle.test'
    assert result['replayable_benchmark_journal'] is False


@pytest.mark.parametrize('bad', ['truncated', 'missing_actor', 'bad_mapping', 'autopilot', 'bad_attribute', 'tick'])
def test_projection_rejects_unsupported_or_incomplete_capture(bad):
    begin, end = observed()
    if bad == 'truncated':
        begin['blueprint_details']['truncated'] = True
    elif bad == 'missing_actor':
        end['returned_actors'] = limited([])
    elif bad == 'bad_mapping':
        end['completed_registrations']['items'][0]['command_index'] = 0
    elif bad == 'autopilot':
        begin['blueprint_details']['items'][0]['autopilot'] = True
    elif bad == 'bad_attribute':
        begin['blueprint_details']['items'][0]['attributes']['items'][0]['type'] = 'unknown'
    else:
        begin['tick'] = True
    with pytest.raises(ValueError):
        project(begin, end)


def test_typed_values_format_for_carla():
    assert attribute_text({'type': 'Bool', 'value': False}) == 'false'
    assert attribute_text({'type': 'RGBColor', 'value': [1, 2, 255]}) == '1,2,255'
    assert attribute_text({'type': 'Float', 'value': 1.25}) == '1.25'


def test_autopilot_projection_requires_explicit_opt_in():
    begin, end = observed()
    for blueprint in begin['blueprint_details']['items']:
        blueprint['autopilot'] = True
    with pytest.raises(ValueError):
        project(begin, end)
    result = project(begin, end, allow_autopilot=True)
    assert all(row['blueprint']['autopilot'] for row in result['commands'])
