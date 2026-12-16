import copy

import pytest

from scripts.compare_restored_route_completion import compare_initial_criterion


def observations(actor_id, frame, value=12):
    ego = {'id': actor_id, 'type': 'vehicle.ego', 'role': 'hero',
           'transform': {'location': [0., 0., 0.], 'rotation': [0., 0., 0.]},
           'velocity': [1., 0., 0.], 'angular_velocity': [0., 0., 0.]}
    world = {'frame': frame, 'end_frame': frame, 'ego_id': actor_id, 'actors': [ego], 'failures': []}
    node = {'type': 'srunner.scenariomanager.scenarioatomics.atomic_criteria.RouteCompletionTest',
            'status': 'RUNNING', 'state_observation': {'status': 'partial',
            'state': {'actor_id': actor_id, 'route_index': value}}}
    tree = {'kind': 'replay_scenario_tree', 'source_frame': 100, 'frame': frame,
            'inventory': {'same_frame': True, 'matches_candidate_frame': True, 'nodes': [node]}}
    return [tree], [world], {'control_replay_source_sha256': 'shared'}, world


def bridge(initial, target):
    a, af, aset, reference = initial
    b, bf, bset, _ = target
    return compare_initial_criterion(a, af, aset, b, bf, bset, source_sha256='shared',
        source_frame=100, reference_frame=reference, criterion='RouteCompletionTest',
        restored_source_actor_id=1)


def test_bridge_accepts_equivalent_states_with_different_actor_ids():
    assert bridge(observations(1, 200), observations(7, 300))['compared_fields_match']


def test_bridge_rejects_different_criterion_or_source():
    with pytest.raises(ValueError, match='criterion observations differ'):
        bridge(observations(1, 200), observations(7, 300, value=13))
    target = list(observations(7, 300))
    target[2] = {'control_replay_source_sha256': 'another-source'}
    with pytest.raises(ValueError, match='replay source differs'):
        bridge(observations(1, 200), target)


def test_bridge_rejects_nonmatching_ego_and_wrong_initial_actor():
    target = observations(7, 300)
    target[1][0]['actors'][0]['transform']['location'][0] = 2.
    with pytest.raises(ValueError, match='ego transform differs'):
        bridge(observations(1, 200), target)
    initial = copy.deepcopy(observations(2, 200))
    with pytest.raises(ValueError, match='initial criterion actor differs'):
        bridge(initial, observations(7, 300))
