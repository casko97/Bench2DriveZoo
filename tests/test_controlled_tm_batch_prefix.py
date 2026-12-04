import copy
import pytest
from feedback_pipeline import controlled_tm_batch_prefix as subject


def fixture():
    marker = {'sequence': 0, 'operation': 'provider_batch', 'label': 'batch_aux',
              'arguments': {'call_id': 0}, 'response': {'returned_none': True},
              'frame_before': 10, 'frame_after': 10}
    settings = {'sequence': 1, 'operation': 'update_vehicle_lights', 'label': 'traffic',
                'arguments': {'actor_id': 2, 'enabled': True}, 'response': {'returned_none': True},
                'frame_before': 10, 'frame_after': 10}
    capture = {'operations': [marker, settings], 'ticks': [{'frame_before': 10, 'operation_start': 0, 'operation_end': 2}]}
    records = [{'kind': 'provider_batch_fix_begin', 'call_id': 0, 'frame': 10},
               {'kind': 'provider_batch_fix_end', 'call_id': 0, 'frame': 10}]
    blueprint = {'autopilot': True, 'traffic_manager_port': 8600}
    recipe = {'commands': [{'expected_error': 'collision', 'blueprint': blueprint},
                           {'expected_error': '', 'blueprint': blueprint}]}
    return capture, records, recipe


def run(capture, records):
    return subject.project(capture, records, [], [], {}, {}, 8600, None)


def test_splices_batch_without_changing_lifecycle_validator(monkeypatch):
    capture, records, recipe = fixture()
    monkeypatch.setattr(subject, 'project_batch', lambda *args, **kwargs: copy.deepcopy(recipe))
    def base(filtered, *args):
        assert len(filtered['operations']) == 1 and filtered['operations'][0]['sequence'] == 0
        assert filtered['ticks'][0]['operation_start'] == 0 and filtered['ticks'][0]['operation_end'] == 1
        return {'frames': [{'events': [], 'tm_settings': [], 'speed_updates': [], 'control': {}}]}
    monkeypatch.setattr(subject, 'project_lifecycle_settings_speed', base)
    result = run(capture, records)
    assert result['frames'][0]['provider_batch'] == recipe
    assert result['replayable_benchmark_journal'] is False


@pytest.mark.parametrize('bad', ['order', 'frame', 'marker', 'traces'])
def test_rejects_unlinked_or_wrong_order(monkeypatch, bad):
    capture, records, recipe = fixture()
    monkeypatch.setattr(subject, 'project_batch', lambda *args, **kwargs: recipe)
    if bad == 'order':
        capture['operations'].reverse()
        for i, row in enumerate(capture['operations']):
            row['sequence'] = i
    elif bad == 'frame':
        records[1]['frame'] = 11
    elif bad == 'marker':
        capture['operations'][0]['response'] = {'returned_bool': False}
    else:
        records.append({'kind': 'trace_error'})
    with pytest.raises(ValueError):
        run(capture, records)


def test_projects_auxiliary_speed_and_destroy_in_lifetime_order(monkeypatch):
    capture, records, recipe = fixture()
    records[1]['responses'] = {'items': [{'actor_id': 0}, {'actor_id': 42}]}
    capture['operations'].append({'sequence': 2, 'operation': 'set_desired_speed', 'label': 'batch_aux',
        'arguments': {'actor_id': 42, 'speed': 15.}, 'response': {'returned_none': True},
        'frame_before': 10, 'frame_after': 10})
    capture['operations'].extend([
        {'sequence': 3, 'operation': 'batch_aux_disable', 'label': 'batch_aux',
         'arguments': {'actor_id': 42, 'enabled': False, 'tm_port': 8600}, 'response': {'returned_none': True},
         'frame_before': 11, 'frame_after': 11},
        {'sequence': 4, 'operation': 'batch_aux_destroy', 'label': 'batch_aux',
         'arguments': {'actor_id': 42}, 'response': {'returned_bool': True}, 'frame_before': 11, 'frame_after': 11}])
    capture['ticks'][0]['operation_end'] = 3
    capture['ticks'].append({'frame_before': 11, 'operation_start': 3, 'operation_end': 5})
    monkeypatch.setattr(subject, 'project_batch', lambda *args, **kwargs: copy.deepcopy(recipe))
    monkeypatch.setattr(subject, 'project_lifecycle_settings_speed', lambda filtered, *args:
                        {'frames': [{}, {}]})
    result = run(capture, records)
    assert result['frames'][0]['batch_aux_speed'] == 15.
    assert result['frames'][1]['batch_aux_destroy'] is True
    assert result['schema'].endswith('-v2')
    capture['operations'][4]['response'] = {'returned_bool': False}
    with pytest.raises(ValueError, match='destruction'):
        run(capture, records)
