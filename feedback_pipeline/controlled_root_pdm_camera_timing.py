"""Validate frame alignment for a controlled source/PDM camera comparison."""
import math


def pdm_comparison_timing(bundle, source_report, pdm_report, source_manifest, pdm_manifest):
    payload = bundle['payload']
    candidate, plan = payload['candidate'], payload.get('camera_plan')
    source_frames, pdm_frames = source_manifest.get('frames'), pdm_manifest.get('frames')
    selected_tick = len(candidate['journal']['frames'])
    ticks = pdm_report.get('pdm_rollout_ticks')
    if (not plan or type(ticks) is not int or ticks < 1 or not isinstance(source_frames, list) or
            not isinstance(pdm_frames, list) or source_report.get('failure') is not None or
            pdm_report.get('failure') is not None or source_report.get('controlled_bundle_sha256') != bundle['payload_sha256'] or
            pdm_report.get('bundle_sha256') != bundle['payload_sha256'] or
            source_report.get('selected_boundary_exact') is not True or source_report.get('live_root_continuation_exact') is not True or
            pdm_report.get('selected_boundary_exact') is not True or pdm_report.get('selected_boundary_navigation_exact') is not True or
            pdm_report.get('prefix_exact') is not True or pdm_report.get('policy') != 'PDM-Lite' or
            pdm_report.get('pdm_proposal_applied') is not True or
            pdm_report.get('control_observations', {}).get('mismatched_ticks') != 0 or
            source_report.get('trigger_frame') != payload['trigger_frame'] or
            source_report.get('trigger_selected_frame') != candidate['frame'] or
            source_report.get('trigger_selected_tick') != selected_tick or pdm_report.get('selected_tick') != selected_tick or
            type(pdm_report.get('selected_target_frame')) is not int):
        raise ValueError('camera inputs do not match the controlled PDM rollout')
    if plan.get('configs') is not None and (source_manifest.get('camera_configurations') != plan['configs'] or
                                            pdm_manifest.get('camera_configurations') != plan['configs']):
        raise ValueError('camera configurations differ from the controlled bundle')
    boundary = selected_tick - plan['first_capture_tick']
    trigger = boundary + payload['trigger_frame'] - candidate['frame']
    count = boundary + 1 + ticks
    if (not 0 <= boundary < count or not 0 <= trigger < count or len(pdm_frames) != count or len(source_frames) < count or
            pdm_report.get('camera_frames') != count or source_report.get('source_camera_frames') != len(source_frames) or
            source_frames[boundary].get('frame') != candidate['frame'] or
            pdm_frames[boundary].get('frame') != pdm_report['selected_target_frame'] or
            source_frames[trigger].get('frame') != payload['trigger_frame']):
        raise ValueError('boundary, callback or PDM camera window differs')
    for frames in (source_frames[:count], pdm_frames):
        base = frames[0].get('elapsed_seconds')
        if type(base) not in (int, float) or not math.isfinite(base):
            raise ValueError('invalid PDM camera timing')
        for index, row in enumerate(frames):
            timestamp = row.get('elapsed_seconds')
            if (type(timestamp) not in (int, float) or not math.isfinite(timestamp) or
                    abs((timestamp - base) - index * .05) > 1e-4):
                raise ValueError('PDM camera frames are not aligned with the controlled 20 Hz schedule')
    return {'selected_boundary': {'frame_index': boundary, 'video_seconds': boundary / 20.,
                                  'source_frame': candidate['frame'], 'pdm_frame': pdm_report['selected_target_frame']},
            'pdm_first_applied_frame_index': boundary + 1,
            'synthetic_source_callback': {'frame_index': trigger, 'video_seconds': trigger / 20.,
                                          'source_frame': payload['trigger_frame']},
            'frames_per_camera': count, 'pdm_control_ticks': ticks,
            'scope': 'CARLA-reported frame IDs; callback exists only in the source'}
