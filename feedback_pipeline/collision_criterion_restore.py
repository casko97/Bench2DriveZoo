"""Guarded collision-criterion setup when no earlier collision was observed."""
import hashlib
from pathlib import Path
import sys

from .outside_route_lanes_restore import CRITERIA_SOURCE_SHA256
from .route_completion_restore import matching_ego_state


def select_original_collision_candidate(bundle, replay_frame):
    """Select an observed, frame-aligned source criterion for a diagnostic replay."""
    frame = bundle.get('candidate_frame')
    preflight = bundle.get('preflight', {})
    inv = preflight.get('scenario_tree_inventory', {})
    if (type(frame) is not int or preflight.get('candidate_frame') != frame or
            inv.get('start_frame') != frame or inv.get('end_frame') != frame or
            inv.get('truncated') or inv.get('errors') or not inv.get('same_frame') or
            not inv.get('matches_candidate_frame')):
        raise ValueError('original collision inventory is not frame aligned')
    nodes = [n for n in inv.get('nodes', []) if n.get('type') ==
             'srunner.scenariomanager.scenarioatomics.atomic_criteria.CollisionTest']
    if (len(nodes) != 1 or nodes[0].get('status') != 'RUNNING' or
            nodes[0].get('state_observation', {}).get('status') != 'partial'):
        raise ValueError('original collision criterion missing or ambiguous')
    rows = [t for t in bundle.get('ticks', []) if t.get('frame') == frame]
    if len(rows) != 1 or rows[0].get('world', {}).get('frame') != frame:
        raise ValueError('original candidate world missing or ambiguous')
    original, _ = matching_ego_state(rows[0]['world'], replay_frame)
    state = nodes[0]['state_observation']['state']
    if state.get('actor_id') != original.get('id'):
        raise ValueError('original criterion ego differs')
    return state


def validate_fresh_collision_state(state):
    keys = {'actor_id', 'other_actor_id', 'other_actor_type', 'sensor_id', 'collision_id', 'collision_time',
            'collision_location', 'test_status', 'actual_value', 'event_count', 'terminate_on_failure'}
    if (not isinstance(state, dict) or set(state) != keys or state['other_actor_id'] is not None or
            state['other_actor_type'] is not None or type(state['sensor_id']) is not int or state['sensor_id'] < 0 or
            any(state[k] is not None for k in ('collision_id', 'collision_time', 'collision_location')) or
            type(state['event_count']) is not int or state['event_count'] != 0 or
            type(state['actual_value']) not in (int, float) or state['actual_value'] != 0 or
            state['test_status'] not in ('INIT', 'RUNNING') or type(state['terminate_on_failure']) is not bool):
        raise ValueError('prior collision or unsupported collision criterion state')


def start_fresh_collision_criterion(node, state, *, source_path, actor_mapping, world, running_status):
    """Attach a new callback before the next tick in an exclusively owned world.

    The caller must discard the test world on failure after initialization.
    A fresh callback cannot recover pending or unobserved historical contacts.
    """
    path = Path(source_path)
    if hashlib.sha256(path.read_bytes()).hexdigest() != CRITERIA_SOURCE_SHA256:
        raise ValueError('unrecognized benchmark criteria source')
    cls = type(node)
    module = sys.modules.get(cls.__module__)
    if (cls.__name__ != 'CollisionTest' or cls.__module__ != 'srunner.scenariomanager.scenarioatomics.atomic_criteria' or
            not getattr(module, '__file__', None) or Path(module.__file__).resolve() != path.resolve()):
        raise ValueError('unsupported collision criterion identity')
    validate_fresh_collision_state(state)
    source_id, target_id = state['actor_id'], getattr(node.actor, 'id', None)
    if (type(source_id) is not int or type(target_id) is not int or not isinstance(actor_mapping, dict) or
            any(type(a) is not int or type(b) is not int or a < 0 or b < 0 for a, b in actor_mapping.items()) or
            actor_mapping.get(source_id) != target_id or len(set(actor_mapping.values())) != len(actor_mapping)):
        raise ValueError('collision criterion ego mapping differs')
    if (node._other_actor is not None or node._other_actor_type is not None or node._collision_sensor is not None or
            any(getattr(node, k) is not None for k in ('_collision_id', '_collision_time', '_collision_location')) or
            node.events or node.actual_value != 0 or node.test_status != 'INIT' or
            node._terminate_on_failure != state['terminate_on_failure'] or
            getattr(node.status, 'name', None) != 'INVALID'):
        raise ValueError('target collision criterion is not fresh')
    before = world.get_snapshot().frame
    if type(before) is not int or getattr(running_status, 'name', None) != 'RUNNING':
        raise ValueError('invalid world frame or running status')
    node.initialise()
    sensor = node._collision_sensor
    listening = getattr(sensor, 'is_listening', None)
    if callable(listening):
        listening = listening()
    sensor_checks = {'type': getattr(sensor, 'type_id', None),
                     'parent_id': getattr(getattr(sensor, 'parent', None), 'id', None),
                     'listening': listening,
                     'frame_before': before, 'frame_after': world.get_snapshot().frame}
    if (sensor is None or sensor_checks['type'] != 'sensor.other.collision' or
            sensor_checks['parent_id'] != target_id or sensor_checks['listening'] is not True or
            sensor_checks['frame_after'] != before):
        raise RuntimeError('collision sensor setup failed or world advanced; discard the test world: {}'.format(sensor_checks))
    node.test_status = state['test_status']
    node.status = running_status
    return {'scope': 'fresh collision callback with no observed prior event; diagnostic only', 'training_ready': False,
            'source_actor_id': source_id, 'target_actor_id': target_id,
            'source_sensor_id': state['sensor_id'], 'target_sensor_id': getattr(sensor, 'id', None),
            'limitations': ['pending or unobserved past contacts cannot be restored',
                'sensor attachment and scenario/tick ownership require external validation',
                'not complete simulator or scenario restoration']}
