from copy import deepcopy
import pytest
from feedback_pipeline.benchmark_provider_batch_fix_summary import summarize_provider_batch_fix


def limited(items, truncated=False):
    return {'items': items, 'count': len(items) + (1 if truncated else 0), 'truncated': truncated}


def records():
    return [
        {'kind': 'provider_mutation_begin', 'call_id': 3, 'method': 'request_new_batch_actors', 'sequence': 0},
        {'kind': 'provider_batch_fix_begin', 'call_id': 0, 'parent_call_id': 3, 'thread_id': 1, 'sequence': 1,
         'frame': 10, 'tick': False, 'commands': limited([{}, {}])},
        {'kind': 'provider_batch_fix_end', 'call_id': 0, 'parent_call_id': 3, 'thread_id': 1, 'sequence': 2,
         'frame': 10, 'responses': limited([{'actor_id': 0, 'error': 'collision'}, {'actor_id': 9, 'error': ''}]),
         'returned_actors': limited([{'id': 9, 'type': 'vehicle.test'}]),
         'completed_registrations': limited([{'actor_id': 9, 'command_index': 1}]), 'method_error': None},
        {'kind': 'provider_mutation_end', 'call_id': 3, 'method': 'request_new_batch_actors', 'sequence': 3},
    ]


def test_summary_checks_response_index_and_parent():
    result = summarize_provider_batch_fix(records())
    assert result['counts']['successful_responses'] == result['counts']['failed_responses'] == 1
    assert result['calls'][0]['mapping_valid'] is True
    assert result['replayable_journal'] is False
    events = records()
    events[2]['completed_registrations']['items'][0]['command_index'] = 0
    assert summarize_provider_batch_fix(events)['calls'][0]['mapping_valid'] is False


def test_summary_marks_truncation_and_missing_actor():
    events = records()
    events[2]['returned_actors'] = limited([])
    events[2]['completed_registrations'] = limited([])
    assert summarize_provider_batch_fix(events)['calls'][0]['successful_ids_not_returned'] == [9]
    events[1]['commands'] = limited([{}], truncated=True)
    assert summarize_provider_batch_fix(events)['calls'][0]['mapping_valid'] is None


def test_summary_rejects_bad_parent_or_duplicate_call():
    events = records()
    events[1]['parent_call_id'] = 999
    with pytest.raises(ValueError, match='boundaries'):
        summarize_provider_batch_fix(events)
    events = records()
    events.append(deepcopy(events[1]))
    with pytest.raises(ValueError, match='duplicate'):
        summarize_provider_batch_fix(events)


def test_summary_distinguishes_complete_missing_and_truncated_blueprints():
    events = records()
    assert summarize_provider_batch_fix(events)['calls'][0]['blueprint_details_complete'] is None
    detail = {'id': 'vehicle.test', 'attributes': limited([{'id': 'role_name', 'type': 'String', 'value': 'background',
              'is_modifiable': True}]), 'autopilot': True, 'traffic_manager_port': 8000}
    events[1]['blueprint_details'] = limited([detail, deepcopy(detail)])
    assert summarize_provider_batch_fix(events)['calls'][0]['blueprint_details_complete'] is True
    events[1]['blueprint_details']['items'][1]['attributes']['truncated'] = True
    result = summarize_provider_batch_fix(events)
    assert result['calls'][0]['blueprint_details_complete'] is False
    assert result['counts']['incomplete_blueprint_details'] == 1
