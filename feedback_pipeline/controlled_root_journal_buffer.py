"""Timed selection of controlled root journals, not simulator checkpoints."""
import copy
import json
import math

from .controlled_boundary_buffer import ControlledBoundaryBuffer
from .controlled_reactive_boundary import canonical_bytes, digest
from .controlled_root_lifecycle_evidence import validate_root_lifecycle_evidence

SCHEMA = 'controlled-root-journal-candidate-v1'
SCOPE = 'controlled root journal evidence; not a simulator snapshot or replay recipe'


def make_root_journal_candidate(*, episode_id, frame, elapsed_seconds, journal, root_observations):
    value = {'schema': SCHEMA, 'scope': SCOPE, 'episode_id': episode_id, 'frame': frame,
             'elapsed_seconds': elapsed_seconds, 'journal': journal, 'journal_sha256': digest(journal),
             'root_observations': root_observations}
    return validate_root_journal_candidate(json.loads(canonical_bytes(value)))


def validate_root_journal_candidate(value):
    if (not isinstance(value, dict) or set(value) != {'schema', 'scope', 'episode_id', 'frame',
            'elapsed_seconds', 'journal', 'journal_sha256', 'root_observations'} or
            value.get('schema') != SCHEMA or value.get('scope') != SCOPE or
            type(value.get('episode_id')) is not int or value['episode_id'] < 0 or
            type(value.get('frame')) is not int or value['frame'] < 0 or
            type(value.get('elapsed_seconds')) not in (int, float) or
            not math.isfinite(value['elapsed_seconds']) or value['elapsed_seconds'] < 0 or
            digest(value['journal']) != value['journal_sha256']):
        raise ValueError('invalid controlled root journal candidate')
    validate_root_lifecycle_evidence(value['journal'], value['root_observations'])
    canonical_bytes(value)
    return copy.deepcopy(value)


class ControlledRootJournalBuffer(ControlledBoundaryBuffer):
    """Use timed selection without treating journal evidence as a checkpoint."""
    def _encode_candidate(self, boundary):
        value = validate_root_journal_candidate(boundary)
        return value, canonical_bytes(value)
