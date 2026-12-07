from copy import deepcopy

import pytest

from feedback_pipeline.controlled_reactive_boundary import digest, make_boundary, validate_boundary


def boundary():
    journal = {'schema': 'controlled-tm-settings-batch-prefix-v2', 'replayable_benchmark_journal': False,
               'frames': [{'control': {'brake': 1.}}]}
    return make_boundary(episode_id=1, frame=20, elapsed_seconds=1., journal=journal,
        source_ids={'expert': 10, 'traffic_new': 11}, auxiliary_id=12,
        provider_cache={'version': 1, 'actors': [{'source_actor_id': n} for n in (10, 11, 12)]},
        road_membership={'version': 1}, road_inputs={'version': 1, 'source_actor_id': 11},
        source_prefix=[{'state': 'sampled'}], initial_weather={}, fixed_props=[], identity={}, actor_attributes={})


def test_boundary_freezes_and_rejects_modified_journal():
    value = boundary()
    original_digest = digest(value)
    clone = validate_boundary(value)
    clone['journal']['frames'][0]['control']['brake'] = 0.
    assert digest(value) == original_digest
    with pytest.raises(ValueError, match='modified controlled prefix'):
        validate_boundary(clone)


def test_boundary_rejects_aliases_and_cache_mismatch():
    value = boundary()
    duplicate = deepcopy(value)
    duplicate['auxiliary_actor_id'] = duplicate['source_actor_ids']['expert']
    with pytest.raises(ValueError, match='actor IDs'):
        validate_boundary(duplicate)
    missing = deepcopy(value)
    missing['provider_cache']['actors'].pop()
    with pytest.raises(ValueError, match='provider cache'):
        validate_boundary(missing)


def test_legacy_record_remains_readable_but_has_no_selection_time():
    value = boundary()
    value['schema'] = 'controlled-reactive-boundary-v1'
    del value['elapsed_seconds']
    assert validate_boundary(value)['schema'] == 'controlled-reactive-boundary-v1'
