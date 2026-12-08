"""Timed selection of controlled root journals, not simulator checkpoints."""
import copy
import json
import math

from .controlled_boundary_buffer import ControlledBoundaryBuffer
from .controlled_reactive_boundary import canonical_bytes, digest
from .controlled_root_lifecycle_evidence import validate_root_lifecycle_evidence
from .controlled_root_bootstrap import validate_bootstrap

SCHEMA = 'controlled-root-journal-candidate-v1'
BOUNDARY_SCHEMA = 'controlled-root-journal-candidate-v2'
BOOTSTRAP_SCHEMA = 'controlled-root-journal-candidate-v3'
SCOPE = 'controlled root journal evidence; not a simulator snapshot or replay recipe'


def make_root_journal_candidate(*, episode_id, frame, elapsed_seconds, journal, root_observations, boundary_state=None,
                                bootstrap=None):
    if bootstrap is not None and boundary_state is None:
        raise ValueError('bootstrap requires boundary observations')
    value = {'schema': BOOTSTRAP_SCHEMA if bootstrap is not None else BOUNDARY_SCHEMA if boundary_state is not None else SCHEMA,
             'scope': SCOPE, 'episode_id': episode_id, 'frame': frame,
             'elapsed_seconds': elapsed_seconds, 'journal': journal, 'journal_sha256': digest(journal),
             'root_observations': root_observations}
    if boundary_state is not None:
        value['boundary_state'] = boundary_state
    if bootstrap is not None:
        value['bootstrap'] = bootstrap
    return validate_root_journal_candidate(json.loads(canonical_bytes(value)))


def validate_root_journal_candidate(value):
    keys = {'schema', 'scope', 'episode_id', 'frame', 'elapsed_seconds', 'journal', 'journal_sha256', 'root_observations'}
    if isinstance(value, dict) and value.get('schema') in (BOUNDARY_SCHEMA, BOOTSTRAP_SCHEMA):
        keys.add('boundary_state')
    if isinstance(value, dict) and value.get('schema') == BOOTSTRAP_SCHEMA:
        keys.add('bootstrap')
    if (not isinstance(value, dict) or set(value) != keys or
            value.get('schema') not in (SCHEMA, BOUNDARY_SCHEMA, BOOTSTRAP_SCHEMA) or value.get('scope') != SCOPE or
            type(value.get('episode_id')) is not int or value['episode_id'] < 0 or
            type(value.get('frame')) is not int or value['frame'] < 0 or
            type(value.get('elapsed_seconds')) not in (int, float) or
            not math.isfinite(value['elapsed_seconds']) or value['elapsed_seconds'] < 0 or
            digest(value['journal']) != value['journal_sha256']):
        raise ValueError('invalid controlled root journal candidate')
    validate_root_lifecycle_evidence(value['journal'], value['root_observations'])
    if value['schema'] in (BOUNDARY_SCHEMA, BOOTSTRAP_SCHEMA):
        boundary = value['boundary_state']
        if (not isinstance(boundary, dict) or set(boundary) != {'sample', 'root_snapshots'} or
                not isinstance(boundary['sample'], dict) or
                set(boundary['sample']) != {'boundary', 'provider', 'vehicle_lights'} or
                not isinstance(boundary['root_snapshots'], dict) or
                set(boundary['root_snapshots']) != {'triggerer', 'distance', 'timeout', 'parallel', 'sequence', 'criterion', 'root'} or
                any(not isinstance(item, dict) for item in boundary['root_snapshots'].values())):
            raise ValueError('invalid controlled root boundary observations')
    if value['schema'] == BOOTSTRAP_SCHEMA:
        bootstrap = validate_bootstrap(value['bootstrap'])
        actors = value['journal'].get('actors')
        if (not isinstance(actors, list) or any(not isinstance(actor, dict) or not isinstance(actor.get('id'), str)
                                               for actor in actors) or
                {actor.get('id') for actor in actors} != set(bootstrap['actor_attributes']) or
                len(actors) != len(bootstrap['actor_attributes'])):
            raise ValueError('bootstrap actor attributes do not match the journal catalog')
    canonical_bytes(value)
    return copy.deepcopy(value)


class ControlledRootJournalBuffer(ControlledBoundaryBuffer):
    """Use timed selection without treating journal evidence as a checkpoint."""
    def _encode_candidate(self, boundary):
        value = validate_root_journal_candidate(boundary)
        return value, canonical_bytes(value)
