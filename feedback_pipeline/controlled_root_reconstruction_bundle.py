"""Persist evidence for one restricted controlled root reconstruction.

This is not a simulator snapshot or a general Bench2Drive replay format.
"""
import copy
import json

from .controlled_reactive_boundary import canonical_bytes, digest
from .controlled_root_journal_buffer import BOOTSTRAP_SCHEMA, validate_root_journal_candidate
from .controlled_root_lifecycle_evidence import validate_root_lifecycle_evidence
from .controlled_root_camera_plan import validate_camera_plan
from .controlled_root_policy_route import validate_policy_route
from .controlled_root_navigation_plan import validate_navigation_plan, validate_source_navigation
from .controlled_control_observation import summarize_control_observations

SCHEMA = 'controlled-root-reconstruction-bundle-v1'
SCOPE = 'controlled journal reconstruction inputs; not a simulator checkpoint'
TREE_SPEC = {'route_variable': 'feedback_controlled_scenario_active', 'scenario_name': 'feedback_controlled_timeout',
             'timeout_seconds': 4.12, 'distance_m': 5.0, 'trigger_distance_m': 1.5}


def make_bundle(payload):
    value = {'schema': SCHEMA, 'scope': SCOPE, 'payload': payload, 'payload_sha256': digest(payload)}
    return validate_bundle(json.loads(canonical_bytes(value)))


def validate_bundle(value):
    if (not isinstance(value, dict) or set(value) != {'schema', 'scope', 'payload', 'payload_sha256'} or
            value.get('schema') != SCHEMA or value.get('scope') != SCOPE or
            not isinstance(value.get('payload'), dict) or digest(value['payload']) != value.get('payload_sha256')):
        raise ValueError('invalid or modified controlled reconstruction bundle')
    payload = value['payload']
    keys = {'candidate', 'full_journal', 'prefix_samples', 'root_observations', 'continuation',
            'final_state', 'tree_spec', 'trigger_frame'}
    if 'camera_plan' in payload:
        keys.add('camera_plan')
    if 'policy_route' in payload:
        keys.add('policy_route')
    if 'navigation_plan' in payload or 'source_navigation' in payload:
        keys.update(('navigation_plan', 'source_navigation'))
    if 'source_continuation_controls' in payload:
        keys.add('source_continuation_controls')
    if set(payload) != keys:
        raise ValueError('invalid controlled reconstruction payload')
    candidate = validate_root_journal_candidate(payload['candidate'])
    journal, samples, observations = payload['full_journal'], payload['prefix_samples'], payload['root_observations']
    if (candidate['schema'] != BOOTSTRAP_SCHEMA or not isinstance(journal, dict) or
            not isinstance(journal.get('frames'), list) or not isinstance(samples, list) or
            not isinstance(observations, list) or len(samples) != len(journal['frames']) or
            len(observations) != len(journal['frames']) or not isinstance(payload['continuation'], list) or
            not payload['continuation'] or payload['tree_spec'] != TREE_SPEC):
        raise ValueError('invalid controlled reconstruction data')
    count = len(candidate['journal']['frames'])
    if 'camera_plan' in payload:
        validate_camera_plan(payload['camera_plan'], len(journal['frames']), count)
    if 'policy_route' in payload:
        validate_policy_route(payload['policy_route'])
    if 'navigation_plan' in payload:
        if 'policy_route' not in payload:
            raise ValueError('controlled navigation requires a policy route')
        validate_navigation_plan(payload['navigation_plan'], len(journal['frames']), count)
        validate_source_navigation(payload['source_navigation'], payload['navigation_plan'], candidate,
                                   len(journal['frames']), len(payload['continuation']))
    expected = copy.deepcopy(journal)
    expected['frames'] = expected['frames'][:count]
    if (not 1 <= count < len(journal['frames']) or expected != candidate['journal'] or
            observations[:count] != candidate['root_observations'] or
            samples[count - 1] != candidate['boundary_state']['sample'] or
            type(payload['trigger_frame']) is not int or
            not candidate['frame'] <= payload['trigger_frame'] <= candidate['frame'] + len(journal['frames']) - count):
        raise ValueError('selected candidate does not match the recorded continuation')
    if 'source_continuation_controls' in payload:
        controls = payload['source_continuation_controls']
        if (not isinstance(controls, list) or len(controls) != len(payload['continuation']) or not controls or
                not isinstance(controls[0], dict) or
                controls[0].get('command_frame') != candidate['frame'] + len(journal['frames']) - count):
            raise ValueError('invalid source continuation control coverage')
        if summarize_control_observations(controls)['mismatched_ticks']:
            raise ValueError('source continuation control observation differs')
    validate_root_lifecycle_evidence(journal, observations)
    final = payload['final_state']
    if (not isinstance(final, dict) or set(final) != {'source_episode', 'source_actor_ids', 'start_evidence',
            'triggerer', 'distance', 'timeout', 'parallel', 'sequence', 'criterion', 'root', 'provider_cache', 'background'} or
            type(final['source_episode']) is not int or final['source_episode'] != candidate['episode_id'] or
            not isinstance(final['source_actor_ids'], dict) or set(final['source_actor_ids']) != {'expert', 'traffic_new'} or
            any(type(ident) is not int or ident < 0 for ident in final['source_actor_ids'].values()) or
            len(set(final['source_actor_ids'].values())) != 2 or
            any(not isinstance(final[key], dict) for key in set(final) - {'source_episode'})):
        raise ValueError('invalid controlled source boundary state')
    canonical_bytes(value)
    return copy.deepcopy(value)
