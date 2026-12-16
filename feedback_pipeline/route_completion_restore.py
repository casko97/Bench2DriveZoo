"""Guarded restoration of an in-progress benchmark route-completion criterion."""
import hashlib
import math
from pathlib import Path
import sys

from .outside_route_lanes_restore import CRITERIA_SOURCE_SHA256
from .scenario_tree_state_observation import lane_route_digest


def matching_ego_state(source_frame, reference_frame):
    """Check two same-time observations without assuming episode-local IDs match."""
    def ego(frame):
        actors = [a for a in frame.get('actors', []) if a.get('id') == frame.get('ego_id')]
        if len(actors) != 1 or frame.get('failures') or frame.get('end_frame') != frame.get('frame'):
            raise ValueError('ego observation missing or non-atomic')
        return actors[0]
    source_ego, ref_ego = ego(source_frame), ego(reference_frame)
    if source_ego.get('type') != ref_ego.get('type') or source_ego.get('role') != ref_ego.get('role'):
        raise ValueError('criterion ego identity differs')
    for key, limit in (('location', .05), ('rotation', .5)):
        a, b = source_ego['transform'][key], ref_ego['transform'][key]
        if len(a) != 3 or len(b) != 3 or any(type(v) not in (int, float) or not math.isfinite(v) for v in a+b):
            raise ValueError('invalid ego transform')
        error = (math.dist(a, b) if key == 'location' else
                 max(abs((x-y+180) % 360-180) for x, y in zip(a, b)))
        if error > limit:
            raise ValueError('criterion ego transform differs')
    for key in ('velocity', 'angular_velocity'):
        a, b = source_ego[key], ref_ego[key]
        if len(a) != 3 or len(b) != 3 or any(type(v) not in (int, float) or not math.isfinite(v) for v in a+b):
            raise ValueError('invalid ego motion')
        if math.dist(a, b) > .05:
            raise ValueError('criterion ego motion differs')
    return source_ego, ref_ego


def select_replay_criterion(records, frames, settings, *, source_sha256, source_frame, reference_frame, criterion):
    """Select a partial criterion observation only when its source and ego agree."""
    if criterion not in ('RouteCompletionTest', 'InRouteTest'):
        raise ValueError('unsupported replay criterion')
    if settings.get('control_replay_source_sha256') != source_sha256 or type(source_frame) is not int:
        raise ValueError('criterion replay source differs')
    trees = [r for r in records if r.get('kind') == 'replay_scenario_tree' and r.get('source_frame') == source_frame]
    if len(trees) != 1:
        raise ValueError('criterion tree missing or ambiguous')
    tree = trees[0]
    inv = tree.get('inventory', {})
    if (inv.get('truncated') or inv.get('errors') or not inv.get('same_frame') or
            not inv.get('matches_candidate_frame')):
        raise ValueError('criterion tree observation invalid')
    nodes = [n for n in inv.get('nodes', []) if n.get('type') ==
             'srunner.scenariomanager.scenarioatomics.atomic_criteria.' + criterion]
    if (len(nodes) != 1 or nodes[0].get('status') != 'RUNNING' or
            nodes[0].get('state_observation', {}).get('status') != 'partial'):
        raise ValueError('running criterion observation missing')
    matched_frames = [r for r in frames if r.get('frame') == tree.get('frame')]
    if len(matched_frames) != 1:
        raise ValueError('criterion world frame missing')
    matching_ego_state(matched_frames[0], reference_frame)
    state = nodes[0]['state_observation']['state']
    if state.get('actor_id') != matched_frames[0]['ego_id']:
        raise ValueError('criterion observation ego differs')
    return state


def select_replay_route_completion(records, frames, settings, *, source_sha256, source_frame, reference_frame):
    return select_replay_criterion(records, frames, settings, source_sha256=source_sha256,
                                   source_frame=source_frame, reference_frame=reference_frame,
                                   criterion='RouteCompletionTest')


def restore_in_progress_route_completion(node, state, *, source_path, actor_mapping):
    """Restore only a fresh criterion and a consistent nonterminal observed state."""
    path = Path(source_path)
    if hashlib.sha256(path.read_bytes()).hexdigest() != CRITERIA_SOURCE_SHA256:
        raise ValueError('unrecognized benchmark criteria source')
    cls = type(node)
    module = sys.modules.get(cls.__module__)
    if (cls.__name__ != 'RouteCompletionTest' or
            cls.__module__ != 'srunner.scenariomanager.scenarioatomics.atomic_criteria' or
            not getattr(module, '__file__', None) or Path(module.__file__).resolve() != path.resolve()):
        raise ValueError('unsupported route completion criterion identity')
    keys = {'actor_id', 'route_index', 'route_length', 'route_transform_sha256', 'route_percentage_at_index',
            'actual_value', 'test_status', 'terminate_on_failure', 'event'}
    if not isinstance(state, dict) or set(state) != keys:
        raise ValueError('invalid route completion state')
    source_id, target_id = state['actor_id'], getattr(node.actor, 'id', None)
    if (type(source_id) is not int or type(target_id) is not int or not isinstance(actor_mapping, dict) or
            any(type(a) is not int or type(b) is not int or a < 0 or b < 0 for a, b in actor_mapping.items()) or
            actor_mapping.get(source_id) != target_id or len(set(actor_mapping.values())) != len(actor_mapping)):
        raise ValueError('route completion ego mapping differs')
    event = node._traffic_event
    if (node._index != 0 or node.actual_value != 0 or node.test_status != 'INIT' or
            not isinstance(node.events, list) or len(node.events) != 1 or node.events[0] is not event or
            getattr(event.get_type(), 'name', None) != 'ROUTE_COMPLETION' or event.get_frame() != 0 or
            event.get_dict() != {'route_completed': 0}):
        raise ValueError('target route completion criterion is not fresh')
    index, length = state['route_index'], state['route_length']
    if (type(index) is not int or type(length) is not int or not 0 <= index < length or
            length != node._route_length or len(node._route_transforms) != length or
            state['route_transform_sha256'] != lane_route_digest(node._route_transforms) or
            len(node._route_accum_perc) != length):
        raise ValueError('route completion route differs')
    actual, percent, saved_event = state['actual_value'], state['route_percentage_at_index'], state['event']
    if (type(actual) not in (int, float) or not math.isfinite(actual) or not 0 <= actual < 100 or
            type(percent) not in (int, float) or not math.isfinite(percent) or
            abs(percent - node._route_accum_perc[index]) > 1e-8 or actual != round(percent, 2) or
            state['test_status'] not in ('INIT', 'RUNNING') or
            type(state['terminate_on_failure']) is not bool or state['terminate_on_failure'] != node._terminate_on_failure or
            not isinstance(saved_event, dict) or set(saved_event) != {'type', 'frame', 'message', 'route_completed'} or
            saved_event['type'] != 'ROUTE_COMPLETION' or saved_event['frame'] != 0 or
            saved_event['route_completed'] != actual or
            saved_event['message'] != 'Agent has completed {} of the route'.format(actual)):
        raise ValueError('unsupported or inconsistent route completion state')
    node._index = index
    node.actual_value = actual
    node.test_status = state['test_status']
    event.set_dict({'route_completed': actual})
    event.set_message(saved_event['message'])
    return {'scope': 'controlled in-progress route completion restore; diagnostic only', 'training_ready': False,
            'source_actor_id': source_id, 'target_actor_id': target_id,
            'route_transform_sha256': state['route_transform_sha256'],
            'limitations': ['source state must be observed and scenario/tick ownership validated externally',
                'terminal completion states and unobserved scenario state are unsupported']}
