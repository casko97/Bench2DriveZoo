import copy
import pytest

from feedback_pipeline.scenario_triggerer_compare import (summarize_continuations, summarize_drive_distance,
    summarize_scenario_timeout, summarize_timeout_criterion, summarize_scenario_sequence, summarize_linked_start,
    summarize_route_root, summarize_background_road)


def row(x, triggered):
    return {'triggerer_status': 'RUNNING',
            'triggerer_state': {'blackboard': {'a': False, 'b': True, 'c': True},
                                'triggered_scenarios': triggered},
            'physics': {'states': {'expert': {'location': [x, 0, 0]}}}, 'provider': {'location': x}}


def test_comparison_distinguishes_physics_and_triggerer_mismatch():
    source = [row(0, ['a']), row(1, ['a', 'b', 'c'])]
    target = copy.deepcopy(source)
    target[1]['physics']['states']['expert']['location'][0] = 1.25
    target[0]['triggerer_state']['blackboard']['a'] = True
    result = summarize_continuations(source, target, ['a', 'b', 'c'])
    assert result['triggerer_equal_frames'] == result['physics_equal_frames'] == 1
    assert result['provider_equal_frames'] == 2
    assert result['max_expert_position_error_m'] == .25
    assert not result['completed_first_scenario_remained_inactive']
    assert result['both_future_scenarios_triggered']


def test_comparison_rejects_missing_or_unaligned_frames():
    with pytest.raises(ValueError, match='nonempty'):
        summarize_continuations([], [], ['a', 'b', 'c'])
    with pytest.raises(ValueError, match='equal lengths'):
        summarize_continuations([row(0, ['a'])], [], ['a', 'b', 'c'])


def test_distance_comparison_reports_different_completion_frames():
    source = [{'drive_distance': {'status': 'RUNNING', 'distance': 1}},
              {'drive_distance': {'status': 'SUCCESS', 'distance': 3}}]
    restored = [{'drive_distance': {'status': 'RUNNING', 'distance': 1}},
                {'drive_distance': {'status': 'RUNNING', 'distance': 2}}]
    result = summarize_drive_distance(source, restored)
    assert result == {'drive_distance_equal_frames': 1, 'drive_distance_first_success_frame': 1,
                      'restored_drive_distance_first_success_frame': None}
    with pytest.raises(ValueError, match='nonempty'):
        summarize_drive_distance([], [])


def test_timeout_comparison_separates_elapsed_error_from_termination_difference():
    source = [{'scenario_timeout': {'status': 'RUNNING', 'elapsed_seconds': 1.0, 'flag': False}},
              {'scenario_timeout': {'status': 'SUCCESS', 'elapsed_seconds': 2.0, 'flag': True}}]
    restored = [{'scenario_timeout': {'status': 'RUNNING', 'elapsed_seconds': 1.1, 'flag': False}},
                {'scenario_timeout': {'status': 'RUNNING', 'elapsed_seconds': 2.0, 'flag': False}}]
    result = summarize_scenario_timeout(source, restored)
    assert result['timeout_semantic_equal_frames'] == 1
    assert result['max_timeout_elapsed_error_seconds'] == pytest.approx(.1)
    assert result['timeout_first_success_frame'] == 1
    assert result['restored_timeout_first_success_frame'] is None
    restored[0]['scenario_timeout']['elapsed_seconds'] = float('nan')
    with pytest.raises(ValueError, match='finite'):
        summarize_scenario_timeout(source, restored)


def test_criterion_comparison_uses_relative_event_frames():
    source = [{'timeout_criterion': {'status': 'FAILURE', 'events': [{'frame': 123, 'relative_frame': 23,
                                                                      'type': 'SCENARIO_TIMEOUT'}]}}]
    target = [{'timeout_criterion': {'status': 'FAILURE', 'events': [{'frame': 623, 'relative_frame': 23,
                                                                      'type': 'SCENARIO_TIMEOUT'}]}}]
    result = summarize_timeout_criterion(source, target)
    assert result['criterion_semantic_equal_frames'] == 1
    assert result['source_events'][0]['frame'] == 123 and result['restored_events'][0]['frame'] == 623
    target[0]['timeout_criterion']['events'][0]['relative_frame'] = 24
    assert summarize_timeout_criterion(source, target)['criterion_semantic_equal_frames'] == 0


def test_scenario_sequence_comparison_detects_different_end_frame():
    source = [{'scenario_sequence': {'end_status': 'INVALID'}},
              {'scenario_sequence': {'end_status': 'RUNNING'}}]
    target = [{'scenario_sequence': {'end_status': 'RUNNING'}},
              {'scenario_sequence': {'end_status': 'RUNNING'}}]
    result = summarize_scenario_sequence(source, target)
    assert result['scenario_sequence_equal_frames'] == 1
    assert result['scenario_end_first_frame'] == 1
    assert result['restored_scenario_end_first_frame'] == 0


def test_linked_start_detects_reactivation_after_end():
    def linked(sequence_flag, triggerer_flag):
        return {'scenario_sequence': {'route_flag': sequence_flag},
                'triggerer_state': {'blackboard': {'scenario': triggerer_flag}}}
    source = [linked(True, True), linked(False, True), linked(False, False)]
    target = copy.deepcopy(source)
    assert summarize_linked_start(source, target, 'scenario')['source_start_flag_stays_false_after_end']
    target[2]['triggerer_state']['blackboard']['scenario'] = True
    assert not summarize_linked_start(source, target, 'scenario')['restored_start_flag_stays_false_after_end']


def test_route_root_summary_detects_parent_or_idle_differences():
    source = [{'route_root': {'status': 'RUNNING', 'idle_status': 'RUNNING'}}]
    target = [{'route_root': {'status': 'RUNNING', 'idle_status': 'INVALID'}}]
    result = summarize_route_root(source, target)
    assert result['route_root_equal_frames'] == 0
    assert result['source_final_route_root']['idle_status'] == 'RUNNING'


def test_background_road_summary_reports_speed_and_membership_mismatches():
    source = [{'background_road': {'desired_speed': 5.0, 'lane_actor_counts': {'lane': 1}}},
              {'background_road': {'desired_speed': 7.0, 'lane_actor_counts': {'lane': 1}}}]
    target = copy.deepcopy(source)
    target[1]['background_road']['desired_speed'] = 7.5
    result = summarize_background_road(source, target)
    assert result == {'background_road_equal_frames': 1, 'max_desired_speed_error': .5,
                      'source_desired_speed_range': [5.0, 7.0]}
