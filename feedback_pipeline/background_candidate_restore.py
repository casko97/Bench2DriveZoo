"""Experimental partial restoration of an inactive-junction background manager.

This consumes a read-only observation, not a simulator or scenario checkpoint.
The caller must discard its disposable world on any error.
"""
import copy
import hashlib
import inspect
import math

from .background_inventory_observation import SCALARS, observe_background_fields
from .benchmark_scenario_inventory_compare import _differences


def resume_running_background(node):
    """Prevent a restored background node from re-running actor initialization."""
    import py_trees
    from srunner.scenarios.background_activity import BackgroundBehavior
    expected = {'initialise': '501eb982db1e2deaa6bdcd27ac82df453f275b8f8c7a732e7eb348a2579a77a3',
                'update': 'f620dcbd8ede4a3cf6f835ec9687745630072f47a16da8ac88518b33ff1832f1'}
    try:
        hashes = {key: hashlib.sha256(inspect.getsource(getattr(BackgroundBehavior, key)).rstrip('\n').encode()).hexdigest()
                  for key in expected}
    except (OSError, TypeError) as exc:
        raise ValueError('background implementation unavailable') from exc
    if type(node) is not BackgroundBehavior or hashes != expected or node.status != py_trees.common.Status.INVALID:
        raise ValueError('unsupported or already active background behavior')
    node.status = py_trees.common.Status.RUNNING
    return {'status': 'RUNNING', 'training_ready': False,
            'scope': 'lifecycle status only; unobserved background state remains unrestored'}


def restore_background_candidate(node, state, actors, source_class, numpy, *, tolerance=0.001):
    if (not isinstance(state, dict) or state.get('schema') != 'feedback-background-observation-v1' or
            set(state.get('scalars', {})) != set(SCALARS) or state.get('active_junctions') != []):
        raise ValueError('unsupported background candidate')
    if not isinstance(actors, dict) or len({a.id for a in actors.values()}) != len(actors):
        raise ValueError('invalid background actor mapping')
    junctions = state.get('junctions')
    if not isinstance(junctions, list):
        raise ValueError('junction observations missing')
    for junction in junctions:
        if (junction.get('entry_sources') != [] or junction.get('actor_dict') != [] or
                any(x.get('actors') for x in junction.get('exit_dict', []))):
            raise ValueError('active junction state is unsupported')

    def actor(ident):
        if type(ident) is not int or ident not in actors:
            raise ValueError('observed background actor is missing')
        return actors[ident]

    def waypoint(row):
        if row is None:
            return None
        wp = node._map.get_waypoint_xodr(row['road_id'], row['lane_id'], row['s'])
        if wp is None:
            location = type(node._ego_actor.get_location())(*row['location'])
            wp = node._map.get_waypoint(location)
        if (wp is None or wp.road_id != row['road_id'] or wp.lane_id != row['lane_id'] or
                wp.section_id != row['section_id'] or abs(wp.s - row['s']) > tolerance):
            raise ValueError('observed background waypoint cannot be resolved')
        location = wp.transform.location
        if math.dist((location.x, location.y, location.z), row['location']) > tolerance:
            raise ValueError('resolved background waypoint differs')
        return wp

    def source(row):
        entry = waypoint(row['entry_lane_waypoint'])
        item = source_class(waypoint(row['waypoint']), [actor(i) for i in row['actors']],
                            entry_lane_wp=entry if entry is not None else '', active=row['active'])
        item.previous_lane_keys = list(row['previous_lane_keys'])
        return item

    for key, value in state['scalars'].items():
        setattr(node, key, value)
    node._ego_wp = waypoint(state['ego_waypoint'])
    node._road_dict = {item['key']: source(item['source']) for item in state['road_sources']}
    if len(node._road_dict) != len(state['road_sources']):
        raise ValueError('duplicate road source')
    node._opposite_sources = [source(item) for item in state['opposite_sources']]
    for attr, key in (('_all_actors', 'all_actors'), ('_opposite_actors', 'opposite_actors'),
                      ('_scenario_stopped_actors', 'stopped_actors'),
                      ('_scenario_stopped_back_actors', 'stopped_back_actors')):
        setattr(node, attr, [actor(i) for i in state[key]])
    node._actors_speed_perc = {actor(item['actor_id']): item['percentage'] for item in state['speed_percentages']}
    if len(node._actors_speed_perc) != len(state['speed_percentages']):
        raise ValueError('duplicate speed actor')
    node._fake_junction_ids = list(state['fake_junction_ids'])
    node._fake_lane_pair_keys = [tuple(item) for item in state['fake_lane_pair_keys']]
    rng = state['random_state']
    node._rng.set_state((rng['algorithm'], numpy.asarray(rng['keys'], dtype=numpy.uint32),
                         rng['position'], rng['has_gauss'], rng['cached_gaussian']))
    expected = copy.deepcopy(state)
    for key in ('all_actors', 'opposite_actors', 'stopped_actors', 'stopped_back_actors'):
        expected[key] = [actor(i).id for i in expected[key]]
    for item in expected['speed_percentages']:
        item['actor_id'] = actor(item['actor_id']).id
    for item in expected['road_sources']:
        item['source']['actors'] = [actor(i).id for i in item['source']['actors']]
    for item in expected['opposite_sources']:
        item['actors'] = [actor(i).id for i in item['actors']]
    observed = observe_background_fields(node)
    differences = []
    _differences(expected, observed, 'background', differences, tolerance)
    if differences:
        raise ValueError('restored background observation differs: {}'.format(differences[:3]))
    return {'scope': 'partial inactive-junction background state only', 'compared_fields_match': True,
            'training_ready': False, 'limitations': ['unobserved behavior fields and blackboard are not restored',
                'source observation may race the scenario worker', 'TM, provider and simulator hidden state are not restored',
                'this is not a complete ScenarioRunner checkpoint']}
