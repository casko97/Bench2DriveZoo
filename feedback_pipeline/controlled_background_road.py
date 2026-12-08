"""A limited road-speed adapter, not the complete BackgroundBehavior update."""
import hashlib
import inspect
import copy
import math

import py_trees
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from srunner.scenarios.background_activity import BackgroundBehavior
from .background_road_membership_probe import capture_road_membership

SCHEMA = 'feedback-controlled-background-road-v1'
METHOD_HASHES = {'_update_road_actors': 'cedc00a62aad705370225dd5be6450dc7956b9b23f4629400023c9d6ae1d27cd',
                 '_set_actors_speed': 'b0629be23644a368dee50ed5fe0f60cd2168c9c89e516001e11b8b520b21edec',
                 '_set_road_actor_speed': '208bc0ba42649ed28423c98ab6d3d07679220f9e81e42134dbe8e4093750b8ba',
                 '_is_location_behind_ego': '4325ab94254791af1f1b2d1e89f39c67def68b257cd929cf39ff3f57f74d24e8'}


def _check_background(background):
    if type(background) is not BackgroundBehavior:
        raise ValueError('unsupported background behavior type')
    try:
        hashes = {name: hashlib.sha256(inspect.getsource(getattr(BackgroundBehavior, name)).encode()).hexdigest()
                  for name in METHOD_HASHES}
    except (OSError, TypeError) as exc:
        raise ValueError('background method source unavailable') from exc
    if hashes != METHOD_HASHES:
        raise ValueError('unsupported background road implementation')
    if any(getattr(getattr(background, name), '__func__', None) is not getattr(BackgroundBehavior, name)
           for name in METHOD_HASHES):
        raise ValueError('background road methods have been overridden')


def _check_membership(background, traffic):
    state = capture_road_membership(background)
    if (len(state['lanes']) != 1 or state['lanes'][0]['actor_ids'] != [traffic.id] or
            state['stopped_actor_ids'] or state['stopped_back_actor_ids'] or
            [entry['source_actor_id'] for entry in state['speed_state']['actors']] != [traffic.id]):
        raise ValueError('controlled background road requires exactly one unstopped traffic actor')
    return state


class ControlledBackgroundRoad(py_trees.behaviour.Behaviour):
    """Tick just two road methods after an explicitly attached boundary state."""
    def __init__(self):
        super().__init__('controlled background road subset')
        self.background = self.traffic = None
        self.enabled = False
        self.last = None

    def attach(self, background, traffic):
        if self.background is not None or self.enabled:
            raise ValueError('background road state already attached')
        _check_background(background)
        if type(getattr(traffic, 'id', None)) is not int or traffic.id < 0:
            raise ValueError('traffic actor must have a valid ID')
        if not isinstance(getattr(background._tm, 'calls', None), list):
            raise ValueError('controlled traffic-manager sink is required')
        _check_membership(background, traffic)
        self.background, self.traffic, self.enabled = background, traffic, True

    def update(self):
        if not self.enabled:
            return py_trees.common.Status.RUNNING
        location = CarlaDataProvider.get_location(self.traffic)
        if location is None:
            raise RuntimeError('background traffic provider location unavailable')
        waypoint = self.background._map.get_waypoint(location)
        if waypoint is None or waypoint.lane_width < self.background._lane_width_threshold:
            raise RuntimeError('controlled background road requires an ordinary-width lane')
        self.background._tm.calls.clear()
        self.background._update_road_actors()
        self.background._set_actors_speed()
        if len(self.background._tm.calls) != 1:
            raise RuntimeError('expected one controlled desired-speed request')
        self.last = {'status': 'RUNNING', 'desired_speed': self.background._tm.calls[0],
                     'road_percentage': self.background._actors_speed_perc[self.traffic],
                     'lane_actor_counts': {key: len(value.actors) for key, value in self.background._road_dict.items()}}
        return py_trees.common.Status.RUNNING


def capture_background_lifecycle(node):
    if (type(node) is not ControlledBackgroundRoad or node.status != py_trees.common.Status.RUNNING or
            node.enabled is not True or node.background is None or node.traffic is None):
        raise ValueError('background road adapter is not at the supported boundary')
    _check_background(node.background)
    membership = _check_membership(node.background, node.traffic)
    result = {'schema': SCHEMA, 'enabled': True}
    if node.last is not None:
        _validate_last(node.last)
        if node.last['lane_actor_counts'] != {lane['lane_key']: len(lane['actor_ids']) for lane in membership['lanes']}:
            raise ValueError('background observation differs from road membership')
        result['last'] = copy.deepcopy(node.last)
    return result


def _validate_last(value):
    if (not isinstance(value, dict) or set(value) != {'status', 'desired_speed', 'road_percentage', 'lane_actor_counts'} or
            value['status'] != 'RUNNING' or not isinstance(value['lane_actor_counts'], dict) or
            any(not isinstance(key, str) or type(count) is not int or count < 0
                for key, count in value['lane_actor_counts'].items()) or
            any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
                for v in (value['desired_speed'], value['road_percentage']))):
        raise ValueError('invalid background road observation')


def restore_background_lifecycle(node, snapshot):
    if (type(node) is not ControlledBackgroundRoad or node.status != py_trees.common.Status.INVALID or
            node.enabled is not True or node.background is None or node.traffic is None or node.last is not None):
        raise ValueError('target background road adapter must be attached and fresh')
    if (not isinstance(snapshot, dict) or set(snapshot) not in ({'schema', 'enabled'}, {'schema', 'enabled', 'last'}) or
            snapshot.get('schema') != SCHEMA or snapshot.get('enabled') is not True):
        raise ValueError('invalid background road adapter snapshot')
    if 'last' in snapshot:
        _validate_last(snapshot['last'])
    _check_background(node.background)
    membership = _check_membership(node.background, node.traffic)
    if ('last' in snapshot and snapshot['last']['lane_actor_counts'] !=
            {lane['lane_key']: len(lane['actor_ids']) for lane in membership['lanes']}):
        raise ValueError('background observation differs from road membership')
    node.last = copy.deepcopy(snapshot.get('last'))
    node.status = py_trees.common.Status.RUNNING
