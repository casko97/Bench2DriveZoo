"""Check whether an exported source contains inputs for the diagnostic probe."""
from .benchmark_background_bootstrap import audit_actor_mutation_support
from .dynamic_actor_coverage import compare_actor_coverage
from .collision_criterion_restore import select_original_collision_candidate, validate_fresh_collision_state
from .route_lights_restore import select_route_lights_state

CAMERAS = ('CAM_FRONT', 'CAM_FRONT_LEFT', 'CAM_FRONT_RIGHT',
           'CAM_BACK', 'CAM_BACK_LEFT', 'CAM_BACK_RIGHT')


def assess_reconstruction_inputs(bundle):
    """Report missing inputs, without claiming a complete or restorable state."""
    reasons = []
    candidate = bundle.get('candidate_frame')
    settings = bundle.get('settings', {})
    if settings.get('diagnostic_tm_hybrid_disabled', False) is not False:
        reasons.append('hybrid-disabled diagnostic source is not supported for reconstruction')
    if type(candidate) is not int:
        return {'status': 'ineligible', 'reasons': ['candidate frame missing'], 'training_ready': False}
    if (settings.get('synchronous_mode') is not True or settings.get('fixed_delta_seconds') != .05):
        reasons.append('requires synchronous 20 Hz source')
    if bundle.get('trace_run_link', {}).get('status') != 'verified':
        reasons.append('source trace is not bound to the collection run')
    rows = bundle.get('window_records', [])
    indexed = {row.get('frame_number'): row for row in rows}
    if len(indexed) != len(rows):
        reasons.append('duplicate recorded window frames')
    missing = [frame for frame in range(candidate - 22, candidate + 61) if frame not in indexed]
    if missing:
        reasons.append('missing required window frames: {}'.format(missing[:10]))
    sensor_issues = []
    for frame in range(candidate - 22, candidate + 61):
        if frame not in indexed:
            continue
        row = indexed[frame]
        metadata = row.get('metadata', {})
        artifacts = row.get('artifacts', {})
        names = ('LIDAR_TOP',) + (CAMERAS if frame >= candidate - 20 and (frame-candidate) % 2 == 0 else ())
        for name in names:
            if name not in artifacts or metadata.get('sensor_frames', {}).get(name) != frame:
                sensor_issues.append((frame, name))
            header = row.get('policy_context', {}).get('sensor_header_observations', {}).get(name, {})
            if (header.get('status') != 'observed_header' or header.get('frame') != frame or
                    header.get('snapshot_frame') != frame or header.get('aligned') is not True):
                sensor_issues.append((frame, name + '_header'))
        if frame >= candidate - 20 and (frame-candidate) % 2 == 0:
            if not row.get('ego_state') or not isinstance(row.get('actor_states'), list):
                sensor_issues.append((frame, 'actor_or_ego_state'))
            for name in ('GPS', 'IMU', 'SPEED'):
                if row.get('policy_context', {}).get('sensor_values', {}).get(name, {}).get('frame') != frame:
                    sensor_issues.append((frame, name))
                if name != 'SPEED':
                    header = row.get('policy_context', {}).get('sensor_header_observations', {}).get(name, {})
                    if (header.get('status') != 'observed_header' or header.get('frame') != frame or
                            header.get('snapshot_frame') != frame or header.get('aligned') is not True):
                        sensor_issues.append((frame, name + '_header'))
    if sensor_issues:
        reasons.append('missing or misaligned recorded inputs: {}'.format(sensor_issues[:10]))
    worlds = {row.get('frame'): row.get('world') for row in bundle.get('ticks', [])}
    coverage = []
    coverage_failures = []
    for frame in range(candidate - 20, candidate + 61, 2):
        if frame not in indexed or frame not in worlds:
            coverage_failures.append((frame, 'window or world observation missing'))
            continue
        try:
            result = compare_actor_coverage(worlds[frame], indexed[frame], 100.)
            if result['missing'] or result['type_mismatches']:
                coverage_failures.append((frame, 'dynamic actor missing or type mismatched'))
            coverage.append(result)
        except (KeyError, TypeError, ValueError) as exc:
            coverage_failures.append((frame, str(exc)))
    if coverage_failures:
        reasons.append('source dynamic-actor coverage incomplete: {}'.format(coverage_failures[:10]))
    actor_matches = [a for row in coverage for a in row['matched']]
    coverage_summary = {'radius_xy_m': 100., 'samples_checked': len(coverage),
                        'missing_or_mismatched_frames': len(coverage_failures),
                        'matched_actor_observations': len(actor_matches),
                        'max_position_error_m': max((a['position_error_m'] for a in actor_matches), default=None),
                        'max_velocity_error_mps': max((a['velocity_error_mps'] for a in actor_matches), default=None)}
    if settings.get('actor_mutation_trace') is not True:
        reasons.append('actor mutation observation was not enabled')
    ticks = [row for row in bundle.get('ticks', []) if row.get('frame') == candidate]
    if len(ticks) != 1 or type(ticks[0].get('world', {}).get('sequence')) is not int:
        reasons.append('candidate world trace observation is missing')
        mutations = None
    else:
        try:
            mutations = audit_actor_mutation_support(bundle.get('trace_events', []), stop_frame=candidate,
                stop_sequence=ticks[0]['world']['sequence'])
        except ValueError as exc:
            reasons.append(str(exc))
            mutations = None
    inventory = bundle.get('preflight', {}).get('scenario_tree_inventory', {})
    if (inventory.get('schema') != 'feedback-scenario-tree-inventory-v1' or
            inventory.get('start_frame') != candidate or inventory.get('end_frame') != candidate or
            inventory.get('truncated') or inventory.get('errors') or not inventory.get('same_frame') or
            not inventory.get('matches_candidate_frame')):
        reasons.append('source scenario inventory is missing or not frame aligned')
    try:
        select_route_lights_state(bundle)
    except (KeyError, TypeError, ValueError) as exc:
        reasons.append('source route-light behavior unsupported: {}'.format(exc))
    trigger_type = bundle.get('trigger_record', {}).get('trigger_type')
    if trigger_type in ('collision', 'outside_route_lanes_infraction', 'stuck') and len(ticks) == 1:
        try:
            state = select_original_collision_candidate(bundle, ticks[0]['world'])
            validate_fresh_collision_state(state)
        except (KeyError, TypeError, ValueError) as exc:
            reasons.append('source collision criterion unsupported: {}'.format(exc))
    elif trigger_type not in ('collision', 'outside_route_lanes_infraction', 'stuck'):
        reasons.append('unsupported or missing trigger type')
    return {'status': 'ineligible' if reasons else 'eligible_for_diagnostic_probe', 'reasons': reasons,
            'training_ready': False, 'required_window_frames': [candidate - 22, candidate + 60],
            'missing_window_frame_count': len(missing), 'misaligned_input_count': len(sensor_issues),
            'source_dynamic_actor_coverage': coverage_summary, 'observed_actor_mutations': mutations,
            'actor_mutation_observed_methods': settings.get('actor_mutation_methods'),
            'walker_control_observation_enabled': settings.get('walker_control_trace') is True,
            'limitations': ['eligibility is not a reconstruction, checkpoint or training acceptance',
                'source trace and selected observer paths do not cover all simulator and scenario state',
                'actor mutation method coverage can be absent on older collection runs',
                'walker control observation can be absent on older collection runs',
                'actor types and camera headers do not establish atomicity or pixel exposure timing']}
