from types import SimpleNamespace
import pytest
from feedback_pipeline.control_alignment import compare_observed_controls


def frame(number, command, observed):
    return SimpleNamespace(frame_number=number, simulation_time_seconds=number / 20,
        policy_context={'policy_command': command, 'ego_control_observed': observed})


def control(steer):
    return {'steer': steer, 'throttle': .5, 'brake': 0.0}


def test_compares_command_to_next_observed_control():
    frames = [frame(10, control(.2), control(0)), frame(11, control(.3), control(.2)),
              frame(12, control(0), control(.4))]
    result = compare_observed_controls(frames)
    assert result['compared_pairs'] == 2 and result['mismatched_pairs'] == 1
    assert result['mismatches'][0]['command_frame'] == 11
    assert result['mismatches'][0]['observed_frame'] == 12
    assert result['max_absolute_difference']['steer'] == pytest.approx(.1)


def test_rejects_missing_controls_and_frame_gaps():
    frames = [frame(10, control(0), control(0)), frame(11, control(0), control(0))]
    del frames[1].policy_context['ego_control_observed']
    with pytest.raises(ValueError, match='lacks'):
        compare_observed_controls(frames)
    frames[1] = frame(12, control(0), control(0))
    with pytest.raises(ValueError, match='consecutive'):
        compare_observed_controls(frames)


@pytest.mark.parametrize('tolerance', [-1, float('nan'), True])
def test_rejects_invalid_tolerance(tolerance):
    with pytest.raises(ValueError, match='tolerance'):
        compare_observed_controls([frame(1, control(0), control(0)),
                                   frame(2, control(0), control(0))], tolerance)
