import copy
from types import SimpleNamespace

import numpy as np
import pytest

import feedback_pipeline.background_candidate_restore as restore
from feedback_pipeline.background_inventory_observation import SCALARS


class Location:
    def __init__(self, x, y, z):
        self.x, self.y, self.z = x, y, z


class Actor:
    def __init__(self, ident):
        self.id = ident

    def get_location(self):
        return Location(1, 2, 0)


class Source:
    def __init__(self, wp, actors, entry_lane_wp='', active=True):
        self.wp, self.actors, self.entry_lane_wp, self.active = wp, actors, entry_lane_wp, active
        self.previous_lane_keys = []


def state():
    rng = np.random.RandomState(3).get_state()
    wp = {'road_id': 17, 'lane_id': 1, 'section_id': 0, 's': 5.,
          'location': [1., 2., 0.], 'rotation': [0., 0., 0.]}
    source = {'waypoint': wp, 'actors': [4], 'entry_lane_waypoint': None,
              'active': True, 'previous_lane_keys': []}
    return {'schema': 'feedback-background-observation-v1', 'scalars': {k: 0 for k in SCALARS},
            'ego_waypoint': wp, 'route_sha256': 'x',
            'random_state': {'algorithm': rng[0], 'keys': rng[1].tolist(), 'position': rng[2],
                             'has_gauss': rng[3], 'cached_gaussian': rng[4]},
            'road_sources': [{'key': '17*1', 'source': source}], 'opposite_sources': [],
            'junctions': [], 'active_junctions': [], 'all_actors': [4], 'opposite_actors': [],
            'stopped_actors': [], 'stopped_back_actors': [],
            'speed_percentages': [{'actor_id': 4, 'percentage': 0.}],
            'fake_junction_ids': [], 'fake_lane_pair_keys': []}


def test_restores_mapped_actors_and_falls_back_to_checked_location(monkeypatch):
    saved = state()
    target = Actor(40)
    waypoint = SimpleNamespace(road_id=17, lane_id=1, section_id=0, s=5.,
                               transform=SimpleNamespace(location=Location(1, 2, 0)))
    world_map = SimpleNamespace(get_waypoint_xodr=lambda *args: None, get_waypoint=lambda loc: waypoint)
    node = SimpleNamespace(_map=world_map, _ego_actor=Actor(99), _rng=np.random.RandomState())
    expected = copy.deepcopy(saved)
    expected['all_actors'] = [40]
    expected['road_sources'][0]['source']['actors'] = [40]
    expected['speed_percentages'][0]['actor_id'] = 40
    monkeypatch.setattr(restore, 'observe_background_fields', lambda node: expected)
    result = restore.restore_background_candidate(node, saved, {4: target}, Source, np)
    assert result['compared_fields_match'] and not result['training_ready']
    assert node._road_dict['17*1'].actors == [target]
    assert node._ego_wp is waypoint


def test_rejects_active_junction_and_wrong_waypoint():
    saved = state()
    saved['active_junctions'] = [{}]
    with pytest.raises(ValueError, match='unsupported'):
        restore.restore_background_candidate(None, saved, {}, Source, np)
    saved = state()
    waypoint = SimpleNamespace(road_id=99, lane_id=1, section_id=0, s=5.)
    node = SimpleNamespace(_map=SimpleNamespace(get_waypoint_xodr=lambda *args: waypoint),
                           _ego_actor=Actor(99))
    with pytest.raises(ValueError, match='cannot be resolved'):
        restore.restore_background_candidate(node, saved, {4: Actor(40)}, Source, np)
