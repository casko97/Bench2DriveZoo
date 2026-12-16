import pytest
from types import SimpleNamespace

from scripts.probe_crossing_candidate_components import compare_actor_box, compare_dynamic_actor_coverage, compare_imu_sample, compare_traffic_lights, observed_background_controls, partition_diagnostic_vehicle_sample, rotation_error_degrees, source_spawn_attributes, validate_initial_imu, source_imu_location_history, warmup_partial_vehicle_poses


def test_observed_background_controls_require_all_mapped_vehicles():
    control = {'steer': 0., 'throttle': 0., 'brake': 1., 'reverse': False,
               'hand_brake': False, 'gear': 0, 'manual_gear_shift': False}
    frame = {'actors': [{'id': 10}, {'id': 11, 'observed_control': control}, {'id': 12}]}
    assert observed_background_controls(frame, [10, 11, 12], 10, 12) == {11: control}
    with pytest.raises(ValueError, match='missing'):
        observed_background_controls(frame, [10, 11, 13], 10, 12)
    frame['actors'].append({'id': 11, 'observed_control': {}})
    with pytest.raises(ValueError, match='duplicate'):
        observed_background_controls(frame, [10, 11, 12], 10, 12)


def test_actor_box_comparison_includes_offset_and_rotation():
    source = {'id': 5, 'type': 'walker.pedestrian.0007', 'bounding_box': {
        'extent': {'x': .2, 'y': .2, 'z': .9}, 'location': {'x': 0., 'y': 0., 'z': 0.},
        'rotation_degrees': {'pitch': 0., 'yaw': 0., 'roll': 0.}}}
    target = SimpleNamespace(id=15, type_id=source['type'], attributes={}, bounding_box=SimpleNamespace(
        extent=SimpleNamespace(x=.2, y=.2, z=.9), location=SimpleNamespace(x=0., y=.03, z=0.),
        rotation=SimpleNamespace(pitch=0., yaw=0., roll=0.)))
    result = compare_actor_box(source, target)
    assert result['max_absolute_component_difference'] == pytest.approx(.03)
    assert result['component_differences']['location.y'] == pytest.approx(.03)


def test_spawn_recipes_require_complete_unique_actor_attributes():
    row = {'kind': 'spawn_recipe_end', 'error': None,
           'actor': {'id': 5, 'type': 'walker.pedestrian.0007',
                     'attributes': {'is_invincible': 'false', 'role_name': 'scenario'}}}
    assert source_spawn_attributes([row], [5])[5]['attributes']['is_invincible'] == 'false'
    with pytest.raises(ValueError, match='incomplete'):
        source_spawn_attributes([row], [5, 6])
    with pytest.raises(ValueError, match='duplicate'):
        source_spawn_attributes([row, row], [5])


def test_pdm_rejects_implausible_initial_imu_but_not_later_impacts():
    validate_initial_imu([0., 0., 9.81, 0., 0., 0., 1.], 2)
    with pytest.raises(ValueError, match='history is not restored'):
        validate_initial_imu([43000., 0., 9.81, 0., 0., 0., 1.], 3)
    validate_initial_imu([200., 0., 9.81, 0., 0., 0., 1.], 10)


def test_imu_history_requires_aligned_consecutive_source_headers():
    def frame(n):
        return {'frame_number': n, 'policy_context': {'sensor_header_observations': {'IMU': {
            'status': 'observed_header', 'aligned': True, 'frame': n, 'timestamp': n * .05,
            'location': {'x': float(n), 'y': 0., 'z': 1.}}}}}
    bundle = {'window_records': [frame(99), frame(100)]}
    result = source_imu_location_history(bundle, 100)
    assert [row['frame'] for row in result['samples']] == [99, 100]
    bundle['window_records'][0]['policy_context']['sensor_header_observations']['IMU']['aligned'] = False
    with pytest.raises(ValueError, match='not aligned'):
        source_imu_location_history(bundle, 100)


def test_imu_audit_compares_aligned_samples_and_rejects_bad_source():
    row = {'policy_context': {'sensor_values': {'IMU': {
        'frame': 101, 'value': [1., 2., 9., 0., 0., 0., 1.]}}}}
    sample = SimpleNamespace(frame=501, accelerometer=SimpleNamespace(x=1.3, y=2.4, z=9.),
                             gyroscope=SimpleNamespace(x=0., y=0., z=0.), compass=1.)
    result = compare_imu_sample({101: row}, 101, sample, True)
    assert result['acceleration_error_mps2'] == pytest.approx(.5)
    assert result['target_frame'] == 501 and result['source_comparable'] is True
    row['policy_context']['sensor_values']['IMU']['frame'] = 100
    with pytest.raises(ValueError, match='invalid'):
        compare_imu_sample({101: row}, 101, sample, True)


def test_partial_vehicle_sample_requires_full_partition_and_a_saved_ego():
    sample = {'complete': False, 'vehicle_count': 2,
              'vehicles': [{'actor_id': 1, 'type_id': 'vehicle.ego'}],
              'failures': [{'actor_id': 2, 'type_id': 'vehicle.other', 'actor_state': {
                  'is_alive': True, 'is_active': True, 'is_dormant': False}}]}
    observed = {1: 'vehicle.ego', 2: 'vehicle.other'}
    assert partition_diagnostic_vehicle_sample(sample, observed, 1, True) == ([1], [2])
    with pytest.raises(ValueError, match='incomplete'):
        partition_diagnostic_vehicle_sample(sample, observed, 1, False)
    with pytest.raises(ValueError, match='does not match'):
        partition_diagnostic_vehicle_sample(sample, observed, 2, True)
    sample['failures'][0]['actor_state']['is_dormant'] = True
    with pytest.raises(ValueError, match='non-dormant'):
        partition_diagnostic_vehicle_sample(sample, observed, 1, True)


def test_hybrid_warmup_uses_pre_boundary_observation_only():
    frames = [{'frame': 99, 'actors': [{'id': 5, 'type': 'vehicle.test'}]},
              {'frame': 100, 'actors': [{'id': 5, 'type': 'vehicle.test'}]}]
    frame, actors = warmup_partial_vehicle_poses(frames, 100, [5], 2)
    assert frame == 99 and actors[5] == frames[0]['actors'][0]
    with pytest.raises(ValueError, match='frame missing'):
        warmup_partial_vehicle_poses(frames, 100, [5], 3)
    with pytest.raises(ValueError, match='actor missing'):
        warmup_partial_vehicle_poses(frames, 100, [6], 2)


def test_dynamic_coverage_does_not_infer_new_actor_identity_from_type():
    source = [{'id': 1, 'type': 'vehicle.ego'}, {'id': 2, 'type': 'vehicle.new',
              'transform': {'location': [1., 2., 3.], 'rotation': [0., 0., 0.]},
              'velocity': [0., 0., 0.], 'angular_velocity': [0., 0., 0.]}]
    ego = SimpleNamespace(id=11, type_id='vehicle.ego')
    removed = SimpleNamespace(id=13, type_id='vehicle.removed')
    point = SimpleNamespace(x=1., y=2., z=3.)
    rotation = SimpleNamespace(pitch=0., yaw=0., roll=0.)
    target = [ego, removed, SimpleNamespace(id=12, type_id='vehicle.new',
                                             get_location=lambda: point, get_velocity=lambda: point,
                                             get_transform=lambda: SimpleNamespace(rotation=rotation),
                                             get_angular_velocity=lambda: point)]
    result = compare_dynamic_actor_coverage(source, target, {1: ego, 3: removed})
    assert result['unmapped_source'][0]['actor_id'] == 2
    assert result['unmapped_target'][0]['actor_id'] == 12
    assert result['unmapped_target'][0]['location'] == [1., 2., 3.]
    assert result['mapped_target_without_source'][0]['source_actor_id'] == 3
    assert not result['missing_or_mismatched_mapped']


def test_rotation_comparison_wraps_at_180_degrees():
    assert rotation_error_degrees([0., 179., 0.], [0., -179., 0.]) == pytest.approx(2.)
    with pytest.raises(ValueError, match='invalid'):
        rotation_error_degrees([0., float('nan'), 0.], [0., 0., 0.])


def test_traffic_light_comparison_matches_locations_and_reports_phase_difference():
    point = SimpleNamespace(x=1., y=2., z=3.)
    light = SimpleNamespace(id=20, get_location=lambda: point, get_state=lambda: 'Green',
                            is_frozen=lambda: False, get_elapsed_time=lambda: 1.)
    source = [{'id': 5, 'transform': {'location': [1., 2., 3.]},
               'state': 'Red', 'frozen': False, 'elapsed': 2.}]
    result = compare_traffic_lights(source, [light])
    assert result['state_or_frozen_mismatches'][0]['source_id'] == 5
    assert result['maximum_elapsed_error_seconds'] == pytest.approx(1.)
    assert not result['unmatched_source_ids']
    assert compare_traffic_lights(source, [light, light])['unmatched_source_ids'] == [5]
