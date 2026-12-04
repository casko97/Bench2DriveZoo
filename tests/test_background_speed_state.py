import json
from types import SimpleNamespace

import pytest

from feedback_pipeline.background_speed_state import capture_speed_state, restore_speed_state


class Actor:
    def __init__(self, ident):
        self.id = ident


def behavior(actors):
    return SimpleNamespace(_actors_speed_perc=actors, _ego_target_speed=60.0, _scenario_max_speed=40)


def test_round_trip_preserves_order_and_remaps_actors():
    a, b = Actor(10), Actor(11)
    state = json.loads(json.dumps(capture_speed_state(behavior({a: 200, b: 25.5}))))
    other_a, other_b = Actor(90), Actor(91)
    target = behavior({})
    restore_speed_state(target, state, {10: other_a, 11: other_b})
    assert list(target._actors_speed_perc.items()) == [(other_a, 200), (other_b, 25.5)]
    assert target._ego_target_speed == 60.0
    assert target._scenario_max_speed == 40


@pytest.mark.parametrize('bad_state,bad_map', [
    ({'version': 2, 'ego_target_speed': 60, 'scenario_max_speed': 40, 'actors': []}, {}),
    ({'version': 1, 'ego_target_speed': float('nan'), 'scenario_max_speed': 40, 'actors': []}, {}),
    ({'version': 1, 'ego_target_speed': 60, 'scenario_max_speed': 40,
      'actors': [{'source_actor_id': 1, 'percentage': 50}]}, {}),
    ({'version': 1, 'ego_target_speed': 60, 'scenario_max_speed': 40,
      'actors': [{'source_actor_id': 1, 'percentage': 50}, {'source_actor_id': 1, 'percentage': 60}]}, {1: Actor(8)}),
    ({'version': 1, 'ego_target_speed': 60, 'scenario_max_speed': 40,
      'actors': [{'source_actor_id': 1, 'percentage': 50}, {'source_actor_id': 2, 'percentage': 60}]},
     {1: Actor(8), 2: Actor(8)}),
])
def test_bad_input_rejected_without_changing_target(bad_state, bad_map):
    actor = Actor(100)
    target = behavior({actor: 99})
    with pytest.raises(ValueError):
        restore_speed_state(target, bad_state, bad_map)
    assert target._actors_speed_perc == {actor: 99}
    assert target._ego_target_speed == 60.0
    assert target._scenario_max_speed == 40


def test_duplicate_source_ids_and_nonfinite_values_are_rejected():
    with pytest.raises(ValueError, match='duplicate'):
        capture_speed_state(behavior({Actor(1): 20, Actor(1): 30}))
    with pytest.raises(ValueError, match='finite'):
        capture_speed_state(behavior({Actor(2): float('inf')}))
