import json
from types import SimpleNamespace

import pytest
from feedback_pipeline.background_road_membership_probe import capture_road_membership, restore_road_membership


class Actor:
    def __init__(self, ident):
        self.id = ident


def make_source():
    a, b = Actor(1), Actor(2)
    source = SimpleNamespace(_road_dict={'a': SimpleNamespace(actors=[a, b]),
                                         'b': SimpleNamespace(actors=[b])},
                             _scenario_stopped_actors=[b], _scenario_stopped_back_actors=[a],
                             _actors_speed_perc={b: 80, a: 20}, _ego_target_speed=30, _scenario_max_speed=0)
    return source


def test_round_trip_preserves_lane_actor_and_speed_order():
    state = json.loads(json.dumps(capture_road_membership(make_source())))
    a, b = Actor(11), Actor(12)
    target = SimpleNamespace()
    restore_road_membership(target, state, {1: a, 2: b})
    assert list(target._road_dict) == ['a', 'b']
    assert target._road_dict['a'].actors == [a, b]
    assert target._road_dict['b'].actors == [b]
    assert target._scenario_stopped_actors == [b]
    assert target._scenario_stopped_back_actors == [a]
    assert list(target._actors_speed_perc.items()) == [(b, 80), (a, 20)]


@pytest.mark.parametrize('bad', ['missing', 'duplicate_lane', 'alias', 'invalid_speed'])
def test_bad_input_leaves_behavior_unchanged(bad):
    state = capture_road_membership(make_source())
    mapping = {1: Actor(11), 2: Actor(12)}
    if bad == 'missing':
        del mapping[2]
    elif bad == 'duplicate_lane':
        state['lanes'].append(state['lanes'][0])
    elif bad == 'alias':
        mapping[2] = Actor(11)
    else:
        state['speed_state']['ego_target_speed'] = float('nan')
    target = SimpleNamespace(_road_dict={'keep': 'unchanged'}, _ego_target_speed=7)
    with pytest.raises(ValueError):
        restore_road_membership(target, state, mapping)
    assert target._road_dict == {'keep': 'unchanged'}
    assert target._ego_target_speed == 7
