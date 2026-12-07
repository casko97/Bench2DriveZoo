import pytest

from feedback_pipeline.controlled_candidate_schedule import ControlledCandidateSchedule


def test_periodic_candidates_and_trigger_are_during_extended_prefix():
    schedule = ControlledCandidateSchedule(first_index=20, final_index=40, interval=3, trigger_index=37)
    assert [i for i in range(41) if schedule.capture(i)] == [20, 23, 26, 29, 32, 35, 38]
    assert [i for i in range(41) if schedule.trigger(i)] == [37]
    # Capture continues after the trigger; the final frame uses the ordinary final-boundary path.
    assert schedule.capture(38) and not schedule.capture(40)


@pytest.mark.parametrize('first,final,interval,trigger', [
    (20, 40, 0, 30), (20, 40, True, 30), (20, 40, 2, 20),
    (20, 40, 2, 40), (20, 20, 2, 20), (-1, 40, 2, 30),
])
def test_invalid_schedule_is_rejected(first, final, interval, trigger):
    with pytest.raises(ValueError):
        ControlledCandidateSchedule(first_index=first, final_index=final, interval=interval, trigger_index=trigger)


def test_candidate_index_is_checked():
    schedule = ControlledCandidateSchedule(first_index=20, final_index=40, interval=2, trigger_index=37)
    for index in (-1, 41, True):
        with pytest.raises(ValueError):
            schedule.capture(index)
