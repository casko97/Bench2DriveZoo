from types import SimpleNamespace
import pytest
from feedback_pipeline.continuation_comparison import compare_continuations


def test_compares_observations_and_the_controls_that_led_to_them():
    def state(x): return {'states': {'expert': {'location': [x, 0., 0.]}}}
    def frame(number, x, throttle):
        return SimpleNamespace(frame_number=number, policy_context={
            'sampled_simulation': state(x),
            'action_for_next_tick': {'throttle': throttle, 'steer': 0., 'brake': 0.}})
    source = [frame(5, 0., .2), frame(6, 1., .4), frame(7, 2., .9)]
    expert = [{'offset': 0, 'source_frame': 5, 'simulation_time_seconds': 0., 'state': state(0.), 'control_applied': None},
              {'offset': 1, 'source_frame': 6, 'simulation_time_seconds': .05, 'state': state(1.1),
               'control_applied': {'throttle': .3, 'steer': .1, 'brake': 0.}},
              {'offset': 2, 'source_frame': 7, 'simulation_time_seconds': .1, 'state': state(2.2),
               'control_applied': {'throttle': .7, 'steer': 0., 'brake': 0.}}]
    result = compare_continuations(source, expert)
    assert result['final_position_distance_m'] == pytest.approx(.2)
    assert result['max_absolute_control_difference']['throttle'] == pytest.approx(.3)
    assert result['compared_ticks'] == 2
    assert result['max_position_distance_time_seconds'] == pytest.approx(.1)
    assert result['source_brake_ticks'] == result['expert_brake_ticks'] == 0
    expert[1]['source_frame'] = 10
    with pytest.raises(ValueError, match='aligned'):
        compare_continuations(source, expert)


def test_completes_sparse_source_command_from_next_observed_control():
    def state(x, control):
        return {'states': {'expert': {'location': [x, 0., 0.]}}, 'ego_control': control}
    sparse = {'steer': .1, 'throttle': .5}
    actual = {'steer': .1, 'throttle': .5, 'brake': 0.}
    source = [SimpleNamespace(frame_number=1, policy_context={'sampled_simulation': state(0., actual), 'action_for_next_tick': sparse}),
              SimpleNamespace(frame_number=2, policy_context={'sampled_simulation': state(1., actual), 'action_for_next_tick': sparse})]
    rows = [{'offset': 0, 'source_frame': 1, 'simulation_time_seconds': 0., 'state': state(0., actual), 'control_applied': None},
            {'offset': 1, 'source_frame': 2, 'simulation_time_seconds': .05, 'state': state(1., actual), 'control_applied': actual}]
    result = compare_continuations(source, rows)
    assert result['source_controls_completed_from_observation'] == 1
    assert result['max_absolute_control_difference']['brake'] == 0.
    source[1].policy_context['sampled_simulation']['ego_control']['steer'] = .7
    with pytest.raises(ValueError, match='does not match'):
        compare_continuations(source, rows)
