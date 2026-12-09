"""Audit aligned controlled source/PDM samples without creating preference labels."""
import copy
import math

from .controlled_control_observation import observe_control
from .controlled_root_pdm_camera_timing import pdm_comparison_timing
from .controlled_root_pdm_rollout import reference_expert_locations
from .controlled_vad_policy import journalable_vad_control, validate_boundary_navigation

SCHEMA = 'controlled-root-pdm-pair-v1'
SCOPE = 'synthetic controlled source and PDM observations; not a preference or training dataset'


def _nav_by_frame(manifest, plan, first_frame, prefix_count, rollout_count):
    if (not isinstance(manifest, dict) or manifest.get('scope') !=
            'controlled GNSS, IMU and synchronously sampled speed; not sensor checkpoint' or
            manifest.get('config') != plan['config'] or not isinstance(manifest.get('frames'), list) or
            len(manifest['frames']) != prefix_count + rollout_count):
        raise ValueError('invalid PDM navigation recording')
    rows = {}
    for index, row in enumerate(manifest['frames']):
        frame = first_frame + index
        if (not isinstance(row, dict) or type(row.get('frame')) is not int or row['frame'] != frame or
                row.get('phase') != ('prefix' if index < prefix_count else 'continuation')):
            raise ValueError('invalid PDM navigation frame sequence')
        for name, length in (('GPS', 3), ('IMU', 7)):
            sample = row.get(name)
            if (not isinstance(sample, dict) or type(sample.get('frame')) is not int or sample['frame'] != frame or
                    not isinstance(sample.get('values'), list) or len(sample['values']) != length or
                    any(type(v) not in (int, float) or not math.isfinite(v) for v in sample['values'])):
                raise ValueError('invalid PDM navigation measurement')
        if any(type(row.get(k)) not in (int, float) or not math.isfinite(row[k])
               for k in ('elapsed_seconds', 'speed_mps', 'snapshot_speed_mps')):
            raise ValueError('invalid PDM navigation timing or speed')
        rows[frame] = row
    return rows


def build_pair(bundle, source_report, pdm_report, rollout, pdm_navigation, source_cameras, pdm_cameras):
    """Return verified relative camera references and aligned post-boundary records.

    Callers must validate the bundle and both camera manifests before this call,
    and verify/copy image bytes before publishing the result.
    """
    timing = pdm_comparison_timing(bundle, source_report, pdm_report, source_cameras, pdm_cameras)
    payload, candidate = bundle['payload'], bundle['payload']['candidate']
    plan, nav_plan = payload['camera_plan'], payload.get('navigation_plan')
    ticks = timing['pdm_control_ticks']
    if (not nav_plan or not isinstance(rollout, dict) or set(rollout) != {'scope', 'source_boundary_frame',
            'target_boundary_frame', 'source_trigger_after_ticks', 'pdm_provenance', 'ticks'} or
            rollout.get('scope') != 'controlled PDM-Lite rollout from the selected boundary; not a benchmark event' or
            rollout['source_boundary_frame'] != candidate['frame'] or
            rollout['target_boundary_frame'] != pdm_report['selected_target_frame'] or
            rollout['source_trigger_after_ticks'] != payload['trigger_frame'] - candidate['frame'] or
            rollout['pdm_provenance'] != pdm_report.get('pdm_provenance') or
            not isinstance(rollout['ticks'], list) or len(rollout['ticks']) != ticks):
        raise ValueError('PDM rollout does not match the controlled bundle')
    selected_tick = len(candidate['journal']['frames'])
    target_boundary = rollout['target_boundary_frame']
    nav_prefix = selected_tick - nav_plan['first_capture_tick'] + 1
    target_nav = _nav_by_frame(pdm_navigation, nav_plan, target_boundary - nav_prefix + 1, nav_prefix, ticks)
    source_nav = {row['frame']: row for row in payload['source_navigation']['frames']}
    validate_boundary_navigation(source_nav[candidate['frame']], target_nav[target_boundary], target_boundary)
    expected_source = reference_expert_locations(payload, selected_tick, ticks)
    source_frames, pdm_frames = source_cameras['frames'], pdm_cameras['frames']
    boundary_index = timing['selected_boundary']['frame_index']
    history = []
    for index in range(boundary_index + 1):
        source, pdm = source_frames[index], pdm_frames[index]
        history.append({'relative_tick': index - boundary_index, 'source_frame': source['frame'],
                        'pdm_frame': pdm['frame'], 'source_images': copy.deepcopy(source['images']),
                        'pdm_images': copy.deepcopy(pdm['images'])})
    paired = []
    prefix_remaining = len(payload['full_journal']['frames']) - selected_tick
    for index, row in enumerate(rollout['ticks']):
        source_frame, target_frame = candidate['frame'] + index + 1, target_boundary + index + 1
        camera_index = boundary_index + index + 1
        source_cam, target_cam = source_frames[camera_index], pdm_frames[camera_index]
        if (not isinstance(row, dict) or row.get('tick') != index + 1 or
                source_cam['frame'] != source_frame or target_cam['frame'] != target_frame or row.get('root_status') != 'RUNNING'):
            raise ValueError('PDM rollout and camera frame sequence differ')
        decision, control, physics = row.get('decision'), row.get('control_observation'), row.get('physics')
        if (not isinstance(decision, dict) or decision.get('frame') != target_frame - 1 or
                type(decision.get('elapsed_seconds')) not in (int, float) or
                not math.isfinite(decision['elapsed_seconds']) or
                abs(decision['elapsed_seconds'] - target_nav[target_frame - 1]['elapsed_seconds']) > 1e-4 or
                decision.get('imu') != target_nav[target_frame - 1]['IMU']['values'] or
                journalable_vad_control(decision.get('policy_control')) != decision.get('requested_control') or
                not isinstance(control, dict) or control.get('command_frame') != target_frame - 1 or
                control.get('observed_frame') != target_frame or control.get('requested') != decision['requested_control'] or
                observe_control(control['command_frame'], control['observed_frame'], control['requested'], control['observed']) != control or
                control.get('matches') is not True or not isinstance(physics, dict)):
            raise ValueError('PDM decision, navigation or observed control differs')
        actual = physics['states']['expert']['location']
        if (row.get('source_expert_location') != expected_source[index] or
                type(row.get('ego_position_difference_m')) not in (int, float) or
                not math.isclose(row['ego_position_difference_m'], math.dist(actual, expected_source[index]), abs_tol=1e-9)):
            raise ValueError('source and PDM trajectory evidence differs')
        if index < prefix_remaining:
            source_state = payload['prefix_samples'][selected_tick + index]['boundary']['vehicles']
            source_control = payload['full_journal']['frames'][selected_tick + index]['control']
            source_control_observation = None
        else:
            source_state = payload['continuation'][index - prefix_remaining]['physics']['states']
            source_state = {'expert': source_state['expert'], 'traffic_new': source_state['traffic']}
            recorded_controls = payload.get('source_continuation_controls')
            source_control_observation = (recorded_controls[index - prefix_remaining] if recorded_controls else None)
            if source_control_observation is not None and (source_control_observation['command_frame'] != source_frame - 1 or
                                                           source_control_observation['observed_frame'] != source_frame):
                raise ValueError('source continuation control is out of frame')
            source_control = source_control_observation['requested'] if source_control_observation is not None else None
        paired.append({'relative_tick': index + 1,
            'source': {'decision_frame': source_frame - 1, 'state_frame': source_frame,
                       'state': copy.deepcopy(source_state), 'requested_control': copy.deepcopy(source_control),
                       'control_observation': copy.deepcopy(source_control_observation),
                       'navigation_at_decision': copy.deepcopy(source_nav[source_frame - 1]),
                       'images': copy.deepcopy(source_cam['images'])},
            'pdm': {'decision_frame': target_frame - 1, 'state_frame': target_frame,
                    'state': {'expert': copy.deepcopy(physics['states']['expert']),
                              'traffic_new': copy.deepcopy(physics['states']['traffic'])},
                    'decision': copy.deepcopy(decision),
                    'control_observation': copy.deepcopy(control), 'navigation_at_decision': copy.deepcopy(target_nav[target_frame - 1]),
                    'images': copy.deepcopy(target_cam['images'])},
            'ego_position_difference_m': row['ego_position_difference_m']})
    return {'schema': SCHEMA, 'scope': SCOPE, 'eligible_for_training': False,
            'reason': 'synthetic trigger and scripted source; no recovered benchmark scenario or preference judgment',
            'bundle_sha256': bundle['payload_sha256'], 'timing': timing, 'pdm_provenance': copy.deepcopy(rollout['pdm_provenance']),
            'policy_route': copy.deepcopy(payload['policy_route']), 'navigation_config': copy.deepcopy(nav_plan['config']),
            'source_policy': 'scripted controls', 'alternate_policy': 'PDM-Lite',
            'source_continuation_control_scope': ('recorded requested controls and next-frame readings; not proof of physics application'
                if payload.get('source_continuation_controls') else
                'source controls after the saved prefix are unavailable in this bundle'),
            'history': history, 'paired_ticks': paired}
