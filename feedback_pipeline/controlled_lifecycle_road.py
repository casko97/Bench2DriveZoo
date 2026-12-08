"""Restricted one-lane road adapter for controlled actor lifecycle experiments.

Actor creation, provider registration and membership changes remain the harness's
responsibility. This does not capture the complete BackgroundBehavior state.
"""
import copy
import math

import py_trees
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider

from .background_road_membership_probe import capture_road_membership
from .controlled_background_road import _check_background

SCHEMA = 'feedback-controlled-lifecycle-road-v1'


def _check_actors(background, actors):
    if (not isinstance(actors, dict) or not 1 <= len(actors) <= 2 or
            any(not isinstance(label, str) or not label or type(getattr(actor, 'id', None)) is not int or actor.id < 0
                for label, actor in actors.items()) or
            len({actor.id for actor in actors.values()}) != len(actors)):
        raise ValueError('expected one or two distinctly labelled road actors')
    membership = capture_road_membership(background)
    ids = [actor.id for actor in actors.values()]
    if (len(membership['lanes']) != 1 or membership['lanes'][0]['actor_ids'] != ids or
            membership['stopped_actor_ids'] or membership['stopped_back_actor_ids'] or
            [entry['source_actor_id'] for entry in membership['speed_state']['actors']] != ids):
        raise ValueError('road membership must match the ordered, unstopped actors')
    return membership


def _validate_last(last, actors, membership):
    if (not isinstance(last, dict) or set(last) != {'status', 'requests', 'lane_actor_counts'} or
            last['status'] != 'RUNNING' or not isinstance(last['requests'], list) or
            len(last['requests']) != len(actors) or
            last['lane_actor_counts'] != {lane['lane_key']: len(lane['actor_ids']) for lane in membership['lanes']}):
        raise ValueError('invalid lifecycle road observation')
    for request, label in zip(last['requests'], actors):
        if (not isinstance(request, dict) or set(request) != {'label', 'desired_speed', 'road_percentage'} or
                request['label'] != label or any(type(request[k]) not in (int, float) or not math.isfinite(request[k])
                    for k in ('desired_speed', 'road_percentage'))):
            raise ValueError('invalid lifecycle road request')


class ControlledLifecycleRoad(py_trees.behaviour.Behaviour):
    def __init__(self):
        super().__init__('controlled lifecycle road subset')
        self.background = None
        self.actors = {}
        self.enabled = False
        self.last = None

    def attach(self, background, actors):
        if self.background is not None or self.enabled:
            raise ValueError('background road state already attached')
        _check_background(background)
        if not isinstance(getattr(background._tm, 'calls', None), list):
            raise ValueError('controlled traffic-manager sink is required')
        _check_actors(background, actors)
        self.background, self.actors, self.enabled = background, dict(actors), True

    def replace_actors(self, actors):
        """Accept a harness-updated membership; never create or destroy actors."""
        if not self.enabled:
            raise ValueError('background road is not attached')
        _check_background(self.background)
        _check_actors(self.background, actors)
        self.actors, self.last = dict(actors), None

    def update(self):
        if not self.enabled:
            return py_trees.common.Status.RUNNING
        _check_actors(self.background, self.actors)
        for actor in self.actors.values():
            location = CarlaDataProvider.get_location(actor)
            if location is None:
                # The guarded ScenarioRunner method skips a newly registered
                # actor until the provider receives its first world tick.
                continue
            waypoint = self.background._map.get_waypoint(location)
            if waypoint is None or waypoint.lane_width < self.background._lane_width_threshold:
                raise RuntimeError('controlled background road requires an ordinary-width lane')
        self.background._tm.calls.clear()
        self.background._update_road_actors()
        self.background._set_actors_speed()
        calls = self.background._tm.calls
        if (len(calls) != len(self.actors) or
                any(not isinstance(call, (tuple, list)) or len(call) != 2 or call[0] != actor.id
                    for call, actor in zip(calls, self.actors.values()))):
            raise RuntimeError('unexpected controlled desired-speed requests')
        membership = _check_actors(self.background, self.actors)
        last = {'status': 'RUNNING', 'requests': [
            {'label': label, 'desired_speed': call[1], 'road_percentage': self.background._actors_speed_perc[actor]}
            for (label, actor), call in zip(self.actors.items(), calls)],
            'lane_actor_counts': {lane['lane_key']: len(lane['actor_ids']) for lane in membership['lanes']}}
        _validate_last(last, self.actors, membership)
        self.last = last
        return py_trees.common.Status.RUNNING


def capture_lifecycle_road(node):
    if (type(node) is not ControlledLifecycleRoad or node.status != py_trees.common.Status.RUNNING or
            node.enabled is not True or node.background is None):
        raise ValueError('lifecycle road adapter is not at the supported boundary')
    _check_background(node.background)
    membership = _check_actors(node.background, node.actors)
    result = {'schema': SCHEMA, 'enabled': True, 'labels': list(node.actors)}
    if node.last is not None:
        _validate_last(node.last, node.actors, membership)
        result['last'] = copy.deepcopy(node.last)
    return result


def restore_lifecycle_road(node, snapshot):
    if (type(node) is not ControlledLifecycleRoad or node.status != py_trees.common.Status.INVALID or
            node.enabled is not True or node.background is None or node.last is not None):
        raise ValueError('target lifecycle road adapter must be attached and fresh')
    if (not isinstance(snapshot, dict) or set(snapshot) not in
            ({'schema', 'enabled', 'labels'}, {'schema', 'enabled', 'labels', 'last'}) or
            snapshot.get('schema') != SCHEMA or snapshot.get('enabled') is not True or
            snapshot.get('labels') != list(node.actors)):
        raise ValueError('invalid lifecycle road snapshot')
    _check_background(node.background)
    membership = _check_actors(node.background, node.actors)
    if 'last' in snapshot:
        _validate_last(snapshot['last'], node.actors, membership)
    node.last = copy.deepcopy(snapshot.get('last'))
    node.status = py_trees.common.Status.RUNNING
