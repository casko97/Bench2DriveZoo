"""Persist limited inputs for the controlled reactive-prefix reconstruction."""
import copy
import hashlib
import json
import math


SCHEMA = 'controlled-reactive-boundary-v2'
LEGACY_SCHEMA = 'controlled-reactive-boundary-v1'


def canonical_bytes(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode('utf-8')


def digest(value):
    return hashlib.sha256(canonical_bytes(value)).hexdigest()


def make_boundary(*, episode_id, frame, elapsed_seconds, journal, source_ids, auxiliary_id, provider_cache,
                  road_membership, road_inputs, source_prefix, initial_weather, fixed_props, identity, actor_attributes):
    value = {'schema': SCHEMA, 'scope': 'restricted controlled replay inputs; not a simulator snapshot',
             'episode_id': episode_id, 'frame': frame, 'elapsed_seconds': elapsed_seconds,
             'journal': journal, 'journal_sha256': digest(journal),
             'source_actor_ids': source_ids, 'auxiliary_actor_id': auxiliary_id, 'provider_cache': provider_cache,
             'road_membership': road_membership, 'road_inputs': road_inputs, 'source_prefix': source_prefix,
             'initial_weather': initial_weather, 'fixed_props': fixed_props, 'identity': identity,
             'actor_attributes': actor_attributes}
    return validate_boundary(json.loads(canonical_bytes(value)))


def validate_boundary(value):
    keys = {'schema', 'scope', 'episode_id', 'frame', 'journal', 'journal_sha256', 'source_actor_ids',
            'auxiliary_actor_id', 'provider_cache', 'road_membership', 'road_inputs', 'source_prefix',
            'initial_weather', 'fixed_props', 'identity', 'actor_attributes'}
    if not isinstance(value, dict) or value.get('schema') not in (SCHEMA, LEGACY_SCHEMA):
        raise ValueError('invalid controlled boundary envelope')
    if value['schema'] == SCHEMA:
        keys.add('elapsed_seconds')
    if (set(value) != keys or
            value['scope'] != 'restricted controlled replay inputs; not a simulator snapshot' or
            type(value['episode_id']) is not int or value['episode_id'] < 0 or
            type(value['frame']) is not int or value['frame'] < 0 or
            (value['schema'] == SCHEMA and (type(value['elapsed_seconds']) not in (int, float) or
             not math.isfinite(value['elapsed_seconds']) or value['elapsed_seconds'] < 0))):
        raise ValueError('invalid controlled boundary envelope')
    journal, ids, aux = value['journal'], value['source_actor_ids'], value['auxiliary_actor_id']
    if (not isinstance(journal, dict) or journal.get('schema') != 'controlled-tm-settings-batch-prefix-v2' or
            journal.get('replayable_benchmark_journal') is not False or
            not isinstance(journal.get('frames'), list) or not journal['frames'] or digest(journal) != value['journal_sha256']):
        raise ValueError('invalid or modified controlled prefix journal')
    if (not isinstance(ids, dict) or set(ids) != {'expert', 'traffic_new'} or
            any(type(v) is not int or v < 0 for v in ids.values()) or type(aux) is not int or aux < 0 or
            len(set(ids.values()) | {aux}) != len(ids) + 1):
        raise ValueError('invalid controlled boundary actor IDs')
    cache = value['provider_cache']
    if (not isinstance(cache, dict) or cache.get('version') != 1 or not isinstance(cache.get('actors'), list) or
            {row.get('source_actor_id') for row in cache['actors'] if isinstance(row, dict)} != set(ids.values()) | {aux} or
            len(cache['actors']) != len(ids) + 1):
        raise ValueError('provider cache does not match boundary actors')
    if (not isinstance(value['road_membership'], dict) or value['road_membership'].get('version') != 1 or
            not isinstance(value['road_inputs'], dict) or value['road_inputs'].get('version') != 1 or
            value['road_inputs'].get('source_actor_id') != ids['traffic_new']):
        raise ValueError('invalid controlled road inputs')
    if (not isinstance(value['source_prefix'], list) or len(value['source_prefix']) != len(journal['frames']) or
            not isinstance(value['initial_weather'], dict) or not isinstance(value['fixed_props'], list) or
            not isinstance(value['identity'], dict) or not isinstance(value['actor_attributes'], dict)):
        raise ValueError('invalid controlled boundary context')
    canonical_bytes(value)
    return copy.deepcopy(value)
