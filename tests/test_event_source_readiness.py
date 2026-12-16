from feedback_pipeline.event_source_readiness import CAMERAS, assess_reconstruction_inputs
from feedback_pipeline.carla_triggers import load_trigger_config
from pathlib import Path


def bundle():
    candidate = 100
    rows = []
    for frame in range(78, 161):
        names = ('LIDAR_TOP',) + (CAMERAS if frame >= 80 and frame % 2 == 0 else ())
        headers = {name: {'status': 'observed_header', 'frame': frame, 'snapshot_frame': frame, 'aligned': True}
                   for name in names + ('GPS', 'IMU')}
        rows.append({'frame_number': frame, 'metadata': {'sensor_frames': {name: frame for name in names}},
                     'artifacts': {name: {} for name in names},
                     'ego_state': {'id': 1, 'type': 'vehicle.ego'}, 'actor_states': [],
                     'policy_context': {'sensor_header_observations': headers,
                         'sensor_values': {name: {'frame': frame} for name in ('GPS', 'IMU', 'SPEED')}}})
    return {'candidate_frame': candidate, 'settings': {'synchronous_mode': True, 'fixed_delta_seconds': .05,
                                                       'actor_mutation_trace': True},
            'trigger_record': {'trigger_type': 'outside_route_lanes_infraction'},
            'preflight': {'candidate_frame': candidate, 'scenario_tree_inventory': {'schema': 'feedback-scenario-tree-inventory-v1',
                'start_frame': candidate, 'end_frame': candidate,
                'same_frame': True, 'matches_candidate_frame': True, 'truncated': False, 'errors': [],
                'nodes': [{'type': 'srunner.scenariomanager.lights_sim.RouteLightsBehavior', 'status': 'RUNNING',
                           'state_observation': {'status': 'partial', 'state': {
                               'previous_night_mode': True, 'radius': 100., 'radius_increase': 15.}}},
                          {'type': 'srunner.scenariomanager.scenarioatomics.atomic_criteria.CollisionTest',
                           'status': 'RUNNING', 'state_observation': {'status': 'partial', 'state': {
                               'actor_id': 1, 'other_actor_id': None, 'other_actor_type': None, 'sensor_id': 12,
                               'collision_id': None, 'collision_time': None, 'collision_location': None,
                               'test_status': 'INIT', 'actual_value': 0., 'event_count': 0,
                               'terminate_on_failure': False}}}]}},
            'trace_run_link': {'status': 'verified'}, 'window_records': rows,
            'ticks': [{'frame': frame, 'world': {'frame': frame, 'end_frame': frame, 'failures': [],
                       'sequence': 10, 'ego_id': 1, 'actors': [{'id': 1, 'type': 'vehicle.ego', 'role': 'hero',
                           'transform': {'location': [0, 0, 0], 'rotation': [0, 0, 0]},
                           'velocity': [0, 0, 0], 'angular_velocity': [0, 0, 0]}]}}
                      for frame in range(80, 161, 2)], 'trace_events': []}


def test_ready_source_requires_extra_lidar_history_and_aligned_header():
    value = bundle()
    assert assess_reconstruction_inputs(value)['status'] == 'eligible_for_diagnostic_probe'
    value['window_records'].pop(0)
    result = assess_reconstruction_inputs(value)
    assert result['status'] == 'ineligible' and result['missing_window_frame_count'] == 1
    value = bundle()
    value['window_records'][22]['policy_context']['sensor_header_observations']['CAM_FRONT']['aligned'] = False
    assert assess_reconstruction_inputs(value)['misaligned_input_count'] == 1


def test_untyped_mutation_and_disabled_trace_are_ineligible():
    value = bundle()
    value['trace_events'] = [
        {'kind': 'actor_mutation_begin', 'call_id': 1, 'sequence': 1, 'frame': 99,
         'actor_id': 1, 'method': 'set_transform'},
        {'kind': 'actor_mutation_end', 'call_id': 1, 'sequence': 2, 'frame': 99,
         'actor_id': 1, 'method': 'set_transform', 'error': None}]
    assert any('unhandled actor mutation' in reason for reason in assess_reconstruction_inputs(value)['reasons'])
    value['trace_events'] = []
    value['settings']['actor_mutation_trace'] = False
    assert any('not enabled' in reason for reason in assess_reconstruction_inputs(value)['reasons'])


def test_hybrid_disabled_diagnostic_source_is_not_reconstruction_eligible():
    value = bundle()
    value['settings']['diagnostic_tm_hybrid_disabled'] = True
    result = assess_reconstruction_inputs(value)
    assert result['status'] == 'ineligible'
    assert 'hybrid-disabled diagnostic source is not supported for reconstruction' in result['reasons']


def test_missing_scenario_or_collision_criterion_is_ineligible():
    value = bundle()
    value['preflight'] = {}
    assert any('scenario inventory' in reason for reason in assess_reconstruction_inputs(value)['reasons'])
    value = bundle()
    value['preflight']['scenario_tree_inventory']['nodes'].pop()
    assert any('collision criterion' in reason for reason in assess_reconstruction_inputs(value)['reasons'])


def test_fresh_collision_criterion_is_required_at_candidate():
    value = bundle()
    value['trigger_record']['trigger_type'] = 'collision'
    state = value['preflight']['scenario_tree_inventory']['nodes'][-1]['state_observation']['state']
    assert assess_reconstruction_inputs(value)['status'] == 'eligible_for_diagnostic_probe'
    state['event_count'] = 1
    assert any('prior collision' in reason for reason in assess_reconstruction_inputs(value)['reasons'])
    value['trigger_record']['trigger_type'] = 'outside_route_lanes_infraction'
    assert any('prior collision' in reason for reason in assess_reconstruction_inputs(value)['reasons'])


def test_lane_trial_profile_selects_lane_without_collision_trigger():
    path = Path(__file__).resolve().parents[1] / 'feedback_pipeline/trigger_config_lane_once.json'
    options = load_trigger_config(path)
    assert options['global_mode'] == 'once'
    assert options['collision'].mode == 'disabled'
    assert options['outside_route_lanes_infraction'].mode == 'once'
