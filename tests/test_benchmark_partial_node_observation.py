from types import SimpleNamespace

import pytest

from feedback_pipeline.scenario_tree_state_observation import _observe_benchmark_partial, observe_node_state


def test_route_timeout_observes_progress_and_future_timeout():
    node = SimpleNamespace(_current_index=3, _route_length=10, _wsize=3,
                           _start_time=1.5, _timeout_value=315.0, timeout=False)
    result = observe_node_state(node, 'srunner.scenariomanager.timer.RouteTimeoutBehavior')
    assert result == {'status': 'partial', 'state': {'route_index': 3, 'route_length': 10,
        'window_size': 3, 'start_time': 1.5, 'timeout_value': 315.0, 'timeout': False}}
    node._current_index = 10
    assert observe_node_state(node, 'srunner.scenariomanager.timer.RouteTimeoutBehavior')['status'] == 'error'


def test_blackboard_absent_and_none_are_distinct_and_not_mutated():
    node = SimpleNamespace(_variable_name='ScenarioRouteNumber0', _variable_value=True)
    board = SimpleNamespace()
    absent = _observe_benchmark_partial(node, 'blackboard_wait', board)
    board.ScenarioRouteNumber0 = None
    present = _observe_benchmark_partial(node, 'blackboard_wait', board)
    assert absent == {'key': 'ScenarioRouteNumber0', 'expected': True, 'present': False, 'value': None}
    assert present['present'] and present['value'] is None
    board.ScenarioRouteNumber0 = object()
    with pytest.raises(ValueError):
        _observe_benchmark_partial(node, 'blackboard_wait', board)


def test_weather_and_lights_are_partial_and_fail_on_invalid_values():
    weather = SimpleNamespace(_current_index=4, _route_length=8, _wsize=3)
    lights = SimpleNamespace(_prev_night_mode=True, _radius=50, _radius_increase=15)
    assert observe_node_state(weather, 'srunner.scenariomanager.weather_sim.RouteWeatherBehavior')['state']['route_index'] == 4
    result = observe_node_state(lights, 'srunner.scenariomanager.lights_sim.RouteLightsBehavior')
    assert result['status'] == 'partial'
    assert result['state']['previous_night_mode'] is True
    lights._radius = float('nan')
    assert observe_node_state(lights, 'srunner.scenariomanager.lights_sim.RouteLightsBehavior')['status'] == 'error'


def test_collision_filter_and_callback_state_are_observed_but_partial():
    kind = 'srunner.scenariomanager.scenarioatomics.atomic_criteria.CollisionTest'
    node = SimpleNamespace(actor=SimpleNamespace(id=1), _other_actor=None, _other_actor_type=None,
                           _collision_sensor=SimpleNamespace(id=7), _collision_id=None,
                           _collision_time=None, _collision_location=None, test_status='INIT',
                           actual_value=0, events=[], _terminate_on_failure=False)
    before = observe_node_state(node, kind)
    assert before['status'] == 'partial'
    assert before['state']['collision_location'] is None
    assert before['state']['sensor_id'] == 7 and before['state']['event_count'] == 0
    node._collision_id, node._collision_time = 3, 5.2
    node._collision_location = SimpleNamespace(x=1., y=2., z=3.)
    node.actual_value, node.events, node.test_status = 1, [object()], 'FAILURE'
    after = observe_node_state(node, kind)
    assert after['state']['collision_location'] == [1., 2., 3.]
    assert after['state']['collision_id'] == 3 and after['state']['event_count'] == 1
    node._collision_location.z = float('nan')
    assert observe_node_state(node, kind)['status'] == 'error'
