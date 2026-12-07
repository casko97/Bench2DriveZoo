from copy import deepcopy

import pytest

from feedback_pipeline.controlled_control_observation import observe_control, summarize_control_observations


def observed(**changes):
    return {**{'throttle': .5, 'steer': .1, 'brake': 0., 'hand_brake': False,
               'reverse': False, 'manual_gear_shift': False, 'gear': 1}, **changes}


def test_automatic_gear_and_next_frame_reading():
    request = {'throttle': .5, 'steer': .1, 'gear': 0}
    first = observe_control(10, 11, request, observed())
    second = observe_control(11, 12, request, observed(throttle=.4))
    assert first['matches'] and not first['manual_gear_checked']
    result = summarize_control_observations([first, second])
    assert result['mismatched_ticks'] == 1
    assert result['first_mismatch_tick'] == 2
    assert result['max_absolute_difference']['throttle'] == pytest.approx(.1)


def test_manual_gear_and_flags_are_compared():
    request = {'manual_gear_shift': True, 'gear': 2, 'reverse': True}
    actual = observed(throttle=0., steer=0., manual_gear_shift=True, gear=3)
    row = observe_control(20, 21, request, actual)
    assert row['manual_gear_checked']
    assert row['flag_mismatches'] == ['reverse', 'gear']
    assert not row['matches']


def test_rejects_bad_frames_and_tampered_evidence():
    with pytest.raises(ValueError, match='frame association'):
        observe_control(10, 12, {}, observed())
    row = observe_control(10, 11, {'throttle': .5, 'steer': .1}, observed())
    altered = deepcopy(row)
    altered['matches'] = False
    with pytest.raises(ValueError, match='inconsistent'):
        summarize_control_observations([altered])
    nonconsecutive = observe_control(12, 13, {'throttle': .5, 'steer': .1}, observed())
    with pytest.raises(ValueError, match='nonconsecutive'):
        summarize_control_observations([row, nonconsecutive])
