from copy import deepcopy

import pytest

from feedback_pipeline.controlled_continuation_journal import validate_extended_journal


def examples():
    frame = {'events': [], 'control': {'throttle': .2}, 'tm_settings': [],
             'speed_updates': [{'label': 'traffic_new', 'speed': 17.}], 'batch_aux_speed': 12.}
    prefix = {'schema': 'controlled-tm-settings-batch-prefix-v2', 'replayable_benchmark_journal': False,
              'actors': [], 'frames': [deepcopy(frame)]}
    extended = deepcopy(prefix)
    extended['frames'].append(deepcopy(frame))
    rows = [{'desired_speed': 17., 'batch_aux': {'desired_speed': 12.}}]
    return prefix, extended, rows, [{'throttle': .2}]


def test_extended_journal_links_prefix_and_observed_commands():
    assert validate_extended_journal(*examples()) == {'prefix_ticks': 1, 'continuation_ticks': 1}


@pytest.mark.parametrize('change', ['prefix', 'control', 'traffic_speed', 'auxiliary_speed', 'mutation', 'missing'])
def test_rejects_missing_or_different_continuation_evidence(change):
    prefix, extended, rows, controls = examples()
    if change == 'prefix':
        extended['frames'][0]['control'] = {'brake': 1.}
    elif change == 'control':
        controls[0] = {'throttle': .3}
    elif change == 'traffic_speed':
        rows[0]['desired_speed'] = 16.
    elif change == 'auxiliary_speed':
        rows[0]['batch_aux']['desired_speed'] = 11.
    elif change == 'mutation':
        extended['frames'][1]['events'] = [{'action': 'destroy'}]
    else:
        extended['frames'].pop()
    with pytest.raises(ValueError):
        validate_extended_journal(prefix, extended, rows, controls)
