from feedback_pipeline.benchmark_spawn_prefix_compare import compare_batch_prefix, compare_spawn_prefix


def records(first, spawn_frame, actor_id=2, model='vehicle.a'):
    rows = [
        {'kind': 'frame', 'frame': first, 'actors': [{'id': 1, 'type': 'vehicle.ego'}]},
        {'kind': 'spawn_recipe_begin', 'call_id': 0, 'frame': first-1, 'sequence': 0, 'request': {'model': 'vehicle.ego'}},
        {'kind': 'spawn_blueprint_resolved', 'call_id': 0, 'frame': first-1, 'blueprint': {'id': 'vehicle.ego'}},
        {'kind': 'spawn_recipe_end', 'call_id': 0, 'frame': first-1, 'actor': {'id': 1, 'type': 'vehicle.ego'}, 'error': None},
        {'kind': 'spawn_recipe_begin', 'call_id': 1, 'frame': spawn_frame, 'sequence': 1, 'request': {'model': model}},
        {'kind': 'spawn_blueprint_resolved', 'call_id': 1, 'frame': spawn_frame, 'blueprint': {'id': model}},
        {'kind': 'spawn_recipe_end', 'call_id': 1, 'frame': spawn_frame, 'actor': {'id': actor_id, 'type': model}, 'error': None},
        {'kind': 'actor_first_observed', 'frame': spawn_frame+1, 'actor': {'id': actor_id, 'type': model}},
    ]
    for index, row in enumerate(rows):
        row['sequence'] = index if index else 3
    rows[1]['sequence'], rows[2]['sequence'], rows[3]['sequence'] = 0, 1, 2
    return rows


def test_spawn_requests_and_dynamic_observations_are_compared():
    source, target = records(10, 11), records(100, 101)
    report = compare_spawn_prefix(source, target, 10, 100, 13, 103)
    assert not report['differences'] and not report['source_issues']
    assert report['source_observed_dynamic_actor_coverage']['later_dynamic_appearances'] == 1
    assert not report['source_observed_dynamic_actor_coverage']['observed_actor_ids_not_in_prior_single_spawn_results']
    target[4]['request']['model'] = 'changed'
    assert any(d['field'] == 'request' for d in compare_spawn_prefix(source, target, 10, 100, 13, 103)['differences'])


def test_incomplete_spawn_is_reported_instead_of_assumed_covered():
    source, target = records(10, 11), records(100, 101)
    del source[6]
    report = compare_spawn_prefix(source, target, 10, 100, 13, 103)
    assert report['source_issues']
    assert report['source_observed_dynamic_actor_coverage']['observed_actor_ids_not_in_prior_single_spawn_results']


def test_nonempty_batch_compares_response_and_normalizes_tm_port():
    def batch(frame, port, error='collision'):
        return [{'kind': 'batch_rpc_begin', 'call_id': 0, 'frame': frame, 'sequence': 0,
                 'do_tick': False, 'commands': [{'type': 'SpawnActor', 'do_after':
                    [{'type': 'SetAutopilot', 'tm_port': port, 'enabled': True}]}]},
                {'kind': 'batch_rpc_end', 'call_id': 0, 'frame': frame, 'sequence': 1,
                 'responses': [{'actor_id': 0, 'error': error}], 'error': None}]
    assert not compare_batch_prefix(batch(11, 8000), batch(101, 9000), 10, 100, 12, 102)['differences']
    assert compare_batch_prefix(batch(11, 8000), batch(101, 9000, ''), 10, 100, 12, 102)['differences']
    malformed = batch(11, 8000)
    malformed[1]['responses'] = []
    assert compare_batch_prefix(malformed, batch(101, 9000), 10, 100, 12, 102)['source_issues']
