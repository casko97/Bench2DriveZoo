from types import SimpleNamespace
import copy
import numpy as np
import pytest
from feedback_pipeline.background_inventory_observation import SCALARS, observe_background_fields
from feedback_pipeline.scenario_tree_state_observation import observe_node_state


def waypoint():
    return SimpleNamespace(road_id=1, section_id=0, lane_id=-1, s=5., transform=SimpleNamespace(
        location=SimpleNamespace(x=1., y=2., z=3.), rotation=SimpleNamespace(pitch=0., yaw=90., roll=0.)))


def background():
    actor1, actor2 = SimpleNamespace(id=10), SimpleNamespace(id=11)
    source = SimpleNamespace(wp=waypoint(), actors=[actor1, actor2], active=True,
                             entry_lane_wp='', previous_lane_keys=['1*-1'])
    data = {key: 0 for key in SCALARS}
    data.update(_ego_state='road', _ego_key='1*-1', _ego_wp=waypoint(), _route=[waypoint()],
                _route_options=['LANEFOLLOW'], _accum_dist=[0.], _rng=np.random.RandomState(9),
                _road_dict={'1*-1': source}, _opposite_sources=[], _junctions=[], _active_junctions=[],
                _all_actors=[actor1, actor2], _opposite_actors=[], _scenario_stopped_actors=[],
                _scenario_stopped_back_actors=[], _actors_speed_perc={}, _fake_junction_ids=[],
                _fake_lane_pair_keys=[['1*-1', '2*-1']])
    return SimpleNamespace(**data)


def test_captures_ordered_background_and_random_state_without_mutation():
    node = background()
    before = node._rng.get_state()
    snapshot = observe_background_fields(node)
    assert snapshot['road_sources'][0]['source']['actors'] == [10, 11]
    assert snapshot['fake_lane_pair_keys'] == [['1*-1', '2*-1']]
    assert snapshot['random_state']['algorithm'] == 'MT19937' and len(snapshot['random_state']['keys']) == 624
    assert np.array_equal(before[1], node._rng.get_state()[1])
    result = observe_node_state(node, 'srunner.scenarios.background_activity.BackgroundBehavior')
    assert result['status'] == 'partial' and result['state'] == snapshot


def test_rejects_nonfinite_or_excessive_collections():
    node = background()
    node._min_radius = float('nan')
    with pytest.raises(ValueError):
        observe_background_fields(node)
    node = background()
    node._route = [waypoint()] * 2049
    with pytest.raises(ValueError, match='collection limit'):
        observe_background_fields(node)


def test_junction_observation_retains_actor_and_source_order():
    node = background()
    wp = waypoint()
    actor1, actor2 = SimpleNamespace(id=10), SimpleNamespace(id=11)
    source = SimpleNamespace(wp=wp, actors=[actor1, actor2], active=True,
                             entry_lane_wp=wp, previous_lane_keys=['1*-1'])
    class Actor:
        def __init__(self, value): self.id = value
    first, second = Actor(10), Actor(11)
    junction = SimpleNamespace(id=3, route_entry_index=1, route_exit_index=2,
        entry_lane_keys=['1*-1'], exit_lane_keys=['2*-1'], route_entry_keys=['1*-1'],
        route_exit_keys=['2*-1'], opposite_entry_keys=[], opposite_exit_keys=[],
        stop_non_route_entries=False, clear_middle=False, inactive_entry_keys=[], inactive_exit_keys=[],
        junctions=[SimpleNamespace(id=3)], entry_wps=[wp], exit_wps=[wp],
        entry_directions={'ref': ['1*-1']}, exit_directions={'ref': ['2*-1']},
        entry_sources=[source], exit_dict={'2*-1': {'actors': [actor2, actor1], 'max_actors': 2,
                                                     'ref_wp': wp, 'max_distance': 30.}},
        actor_dict={first: {'state': 'entry', 'exit_lane_key': '', 'at_oppo_entry_lane': False},
                    second: {'state': 'exit', 'exit_lane_key': '2*-1', 'at_oppo_entry_lane': False}})
    node._junctions = [junction]
    result = observe_background_fields(node)['junctions'][0]
    assert result['entry_sources'][0]['actors'] == [10, 11]
    assert result['exit_dict'][0]['actors'] == [11, 10]
    assert [entry['actor_id'] for entry in result['actor_dict']] == [10, 11]
