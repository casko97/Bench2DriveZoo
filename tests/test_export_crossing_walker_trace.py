import copy

import pytest

from scripts.export_crossing_walker_trace import extract


def records():
    return [
        {'kind': 'frame', 'frame': 10, 'actors': [{'id': 7, 'type': 'walker.pedestrian.0007'}]},
        {'kind': 'walker_control_begin', 'actor_id': 7, 'call_id': 1, 'sequence': 3},
        {'kind': 'walker_control_end', 'actor_id': 7, 'call_id': 1, 'sequence': 4,
         'error': None, 'returned_none': True},
    ]


def test_extract_pairs_control_and_preserves_observed_actor():
    result = extract(records(), 7)
    assert result['replayable'] is False
    assert result['samples'][0]['actor']['type'] == 'walker.pedestrian.0007'
    assert result['control_calls'][0]['end']['sequence'] == 4


@pytest.mark.parametrize('change', ['missing', 'failed', 'cross_actor', 'duplicate'])
def test_extract_rejects_unreliable_control_evidence(change):
    rows = records()
    if change == 'missing':
        rows.pop()
    elif change == 'failed':
        rows[-1]['error'] = {'type': 'RuntimeError'}
    elif change == 'cross_actor':
        rows[-1]['actor_id'] = 8
    else:
        rows.append(copy.deepcopy(rows[-1]))
    with pytest.raises(ValueError, match='incomplete or failed'):
        extract(rows, 7)
