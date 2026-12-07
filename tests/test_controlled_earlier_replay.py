from copy import deepcopy

import pytest

from feedback_pipeline.controlled_earlier_replay import prepare_bridge
from feedback_pipeline.controlled_reactive_boundary import make_boundary


def pair():
    frame = {'events': [], 'control': {'brake': 1.}, 'speed_updates': [{'label': 'traffic_new', 'speed': 20.}],
             'tm_settings': [], 'batch_aux_speed': 20.}
    def make(count):
        journal = {'schema': 'controlled-tm-settings-batch-prefix-v2', 'replayable_benchmark_journal': False,
                   'frames': [deepcopy(frame) for _ in range(count)]}
        return make_boundary(episode_id=1, frame=10 + count, elapsed_seconds=count * .05,
            journal=journal, source_ids={'expert': 10, 'traffic_new': 11}, auxiliary_id=12,
            provider_cache={'version': 1, 'actors': [{'source_actor_id': n} for n in (10, 11, 12)]},
            road_membership={'version': 1}, road_inputs={'version': 1, 'source_actor_id': 11},
            source_prefix=[{'sample': n} for n in range(count)], initial_weather={}, fixed_props=[],
            identity={}, actor_attributes={})
    return make(2), make(4)


def test_bridge_extracts_actions_and_samples():
    earlier, later = pair()
    bridge = prepare_bridge(earlier, later)
    assert bridge['controls'] == [{'brake': 1.}, {'brake': 1.}]
    assert bridge['expected_samples'] == [{'sample': 2}, {'sample': 3}]


@pytest.mark.parametrize('which', ['prefix', 'event', 'setting', 'frame'])
def test_bridge_rejects_unmodeled_mutation_or_unrelated_history(which):
    earlier, later = pair()
    if which == 'prefix':
        later['source_prefix'][0]['sample'] = 99
    elif which in ('event', 'setting'):
        frame = later['journal']['frames'][2]
        frame['events' if which == 'event' else 'tm_settings'] = [{'changed': True}]
        from feedback_pipeline.controlled_reactive_boundary import digest
        later['journal_sha256'] = digest(later['journal'])
    else:
        later['frame'] += 1
    with pytest.raises(ValueError):
        prepare_bridge(earlier, later)
