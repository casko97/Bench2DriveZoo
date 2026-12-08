"""Bind controlled source/replay camera manifests to one reconstruction bundle."""
import math


def comparison_timing(bundle, source_report, replay_report, source_manifest, replay_manifest):
    payload = bundle['payload']
    candidate, plan = payload['candidate'], payload.get('camera_plan')
    source_frames, replay_frames = source_manifest.get('frames'), replay_manifest.get('frames')
    selected_tick = len(candidate['journal']['frames'])
    expected_frames = len(payload['full_journal']['frames']) - plan['first_capture_tick'] + 1 + len(payload['continuation']) if plan else 0
    if (not plan or not isinstance(source_frames, list) or not isinstance(replay_frames, list) or
            len(source_frames) != expected_frames or len(replay_frames) != expected_frames or
            source_report.get('failure') is not None or replay_report.get('failure') is not None or
            source_report.get('controlled_bundle_sha256') != bundle['payload_sha256'] or
            replay_report.get('bundle_sha256') != bundle['payload_sha256'] or
            source_report.get('selected_boundary_exact') is not True or
            source_report.get('live_root_continuation_exact') is not True or
            replay_report.get('selected_boundary_exact') is not True or
            replay_report.get('prefix_exact') is not True or replay_report.get('continuation_exact') is not True or
            source_report.get('source_camera_frames') != expected_frames or replay_report.get('camera_frames') != expected_frames or
            source_report.get('trigger_frame') != payload['trigger_frame'] or
            source_report.get('trigger_selected_frame') != candidate['frame'] or
            source_report.get('trigger_selected_tick') != selected_tick or replay_report.get('selected_tick') != selected_tick or
            type(replay_report.get('selected_target_frame')) is not int):
        raise ValueError('camera inputs do not match the successful controlled reconstruction')
    start = selected_tick - plan['first_capture_tick']
    trigger = start + payload['trigger_frame'] - candidate['frame']
    if (not 0 <= start < expected_frames or not 0 <= trigger < expected_frames or
            source_frames[start].get('frame') != candidate['frame'] or
            replay_frames[start].get('frame') != replay_report['selected_target_frame'] or
            source_frames[trigger].get('frame') != payload['trigger_frame']):
        raise ValueError('selected boundary or trigger is absent from the camera frames')
    for frames in (source_frames, replay_frames):
        base = frames[0].get('elapsed_seconds')
        if type(base) not in (int, float) or not math.isfinite(base):
            raise ValueError('invalid camera timing')
        for index, frame in enumerate(frames):
            timestamp = frame.get('elapsed_seconds')
            if (type(timestamp) not in (int, float) or not math.isfinite(timestamp) or
                    abs((timestamp - base) - index * .05) > 1e-4):
                raise ValueError('camera frames are not aligned with the controlled 20 Hz schedule')
    return {'selected_boundary': {'frame_index': start, 'video_seconds': start / 20.0,
                                  'source_frame': candidate['frame'], 'replay_frame': replay_report['selected_target_frame']},
            'synthetic_source_callback': {'frame_index': trigger, 'video_seconds': trigger / 20.0,
                                          'source_frame': payload['trigger_frame']},
            'frames_per_camera': expected_frames,
            'scope': 'positions use CARLA-reported frame IDs; callback exists only in the source'}
