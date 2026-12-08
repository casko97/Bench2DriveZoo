#!/usr/bin/env python3
"""Audit and render six full-resolution VAD RGB streams from a controlled replay."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess
import cv2
import numpy as np
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.camera_marker_check import rotation_axes
from feedback_pipeline.vad_camera_marker import NAMES
from feedback_pipeline.synthetic_trigger_audit import audit_synthetic_trigger, candidate_filenames
from scripts.compare_controlled_camera_frames import read_image
from scripts.compare_controlled_navigation import validate_recording


def load_manifest(directory, expected_configs):
    value = json.loads((directory / 'manifest.json').read_text())
    if (value.get('scope') != 'controlled camera observations, not a sensor checkpoint' or
            value.get('camera_configurations') != expected_configs or
            tuple(value.get('cameras', {})) != NAMES or not isinstance(value.get('frames'), list) or not value['frames']):
        raise ValueError('unsupported or mismatched VAD camera manifest')
    for i, row in enumerate(value['frames']):
        if (type(row.get('frame')) is not int or row.get('phase') not in ('prefix', 'continuation') or
                set(row.get('images', {})) != set(NAMES) or
                (i and row['frame'] != value['frames'][i-1]['frame'] + 1)):
            raise ValueError('invalid camera frame sequence')
    return value


def metadata(info):
    value = info.get('measurement_metadata') if isinstance(info, dict) else None
    if not isinstance(value, dict) or set(value) != {'timestamp', 'location', 'rotation'}:
        raise ValueError('missing camera measurement metadata')
    numbers = [value['timestamp']]
    for key in ('location', 'rotation'):
        if not isinstance(value[key], list) or len(value[key]) != 3:
            raise ValueError('invalid camera measurement vector')
        numbers += value[key]
    if any(type(number) not in (int, float) or not math.isfinite(number) for number in numbers):
        raise ValueError('non-finite camera measurement metadata')
    return value


def compare(run_dir, video_path):
    run = json.loads((run_dir / 'report.json').read_text())
    configs = run.get('vad_camera_configurations')
    if (run.get('failure') is not None or not isinstance(configs, dict) or set(configs) != set(NAMES) or
            run.get('source_camera_attributes') != run.get('replay_camera_attributes') or
            not isinstance(run.get('source_camera_attributes'), dict) or
            run.get('prefix_first_difference', 'missing') is not None or
            run.get('suffix_summary', {}).get('exact') is not True):
        raise ValueError('expected a completed, state-matched six-camera run')
    source_dir, replay_dir = run_dir / 'source_cameras', run_dir / 'replay_cameras'
    source, replay = load_manifest(source_dir, configs), load_manifest(replay_dir, configs)
    if len(source['frames']) != len(replay['frames']):
        raise ValueError('source and replay camera frame counts differ')
    if run.get('source_camera_frames') != len(source['frames']) or run.get('replay_camera_frames') != len(replay['frames']):
        raise ValueError('camera frame counts do not match run report')
    candidate_frame = run.get('continuation_candidate_frame')
    if candidate_frame is not None:
        candidate_indices = [i for i, row in enumerate(source['frames']) if row['frame'] == candidate_frame]
        if (type(candidate_frame) is not int or len(candidate_indices) != 1 or
                candidate_indices[0] + 1 != run.get('prefix_ticks') or
                source['frames'][candidate_indices[0]]['phase'] != 'continuation'):
            raise ValueError('continuation candidate does not match the recorded camera frame')
    trigger = None
    if 'trigger_scope' in run:
        names = candidate_filenames(run)
        candidates = {name: json.loads((run_dir / name).read_text()) for name in names}
        chosen = next((value for value in candidates.values() if value['frame'] == run.get('trigger_selected_frame')), None)
        source_navigation = json.loads((run_dir / 'source_navigation.json').read_text())
        source_rows = validate_recording(source_navigation, source)
        trigger = audit_synthetic_trigger(run, json.loads((run_dir / 'synthetic_trigger_selection.json').read_text()),
                                          chosen, source_rows, run['prefix_ticks'], candidates)
    if video_path.exists():
        raise FileExistsError(video_path)
    first_a, first_b = source['frames'][0]['elapsed_seconds'], replay['frames'][0]['elapsed_seconds']
    metrics = {name: {'pixel_errors': [], 'source_time_errors': [], 'replay_time_errors': [],
                      'location_errors': [], 'basis_errors': []} for name in NAMES}
    ffmpeg = subprocess.Popen(['ffmpeg', '-hide_banner', '-loglevel', 'error', '-f', 'rawvideo',
        '-pix_fmt', 'bgr24', '-s', '1440x1080', '-r', '20', '-i', '-', '-an', '-c:v', 'libx264',
        '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(video_path)], stdin=subprocess.PIPE, stderr=subprocess.PIPE)
    try:
        for index, (a, b) in enumerate(zip(source['frames'], replay['frames'])):
            if (a['phase'] != b['phase'] or
                    abs((a['elapsed_seconds'] - first_a) - (b['elapsed_seconds'] - first_b)) > 1e-4):
                raise ValueError('camera phase or relative timestamps differ')
            images = {'source': [], 'replay': []}
            for name in NAMES:
                left = read_image(source_dir, a['images'][name], (1600, 900))
                right = read_image(replay_dir, b['images'][name], (1600, 900))
                am, bm = metadata(a['images'][name]), metadata(b['images'][name])
                item = metrics[name]
                item['pixel_errors'].append(float(np.abs(left.astype(np.int16) - right.astype(np.int16)).mean()))
                item['source_time_errors'].append(abs(am['timestamp'] - a['elapsed_seconds']))
                item['replay_time_errors'].append(abs(bm['timestamp'] - b['elapsed_seconds']))
                item['location_errors'].append(max(abs(x-y) for x,y in zip(am['location'], bm['location'])))
                aa, ba = rotation_axes(am['rotation']), rotation_axes(bm['rotation'])
                item['basis_errors'].append(max(abs(x-y) for va,vb in zip(aa,ba) for x,y in zip(va,vb)))
                for label, image in (('source', left), ('replay', right)):
                    panel = cv2.resize(image, (480, 270), interpolation=cv2.INTER_AREA)
                    text = '{} {} {} {}'.format(label.upper(), name, a['phase'], index + 1)
                    cv2.putText(panel, text, (5, 20), cv2.FONT_HERSHEY_SIMPLEX, .43, (0, 0, 0), 3, cv2.LINE_AA)
                    cv2.putText(panel, text, (5, 20), cv2.FONT_HERSHEY_SIMPLEX, .43, (255, 255, 255), 1, cv2.LINE_AA)
                    marker = ('CONTINUATION CANDIDATE' if a['frame'] == candidate_frame else
                              'SELECTED BOUNDARY' if trigger and a['frame'] == trigger['boundary_frame'] else
                              'SYNTHETIC CALLBACK' if trigger and a['frame'] == trigger['trigger_frame'] and label == 'source' else None)
                    if marker:
                        cv2.putText(panel, marker, (5, 42), cv2.FONT_HERSHEY_SIMPLEX, .45, (0, 0, 0), 3, cv2.LINE_AA)
                        cv2.putText(panel, marker, (5, 42), cv2.FONT_HERSHEY_SIMPLEX, .45, (0, 255, 255), 1, cv2.LINE_AA)
                    images[label].append(panel)
            rows = [np.hstack(images[label][offset:offset+3]) for label in ('source', 'replay') for offset in (0, 3)]
            ffmpeg.stdin.write(np.vstack(rows).tobytes())
        ffmpeg.stdin.close()
        message = ffmpeg.stderr.read().decode('utf-8', errors='replace')
        if ffmpeg.wait() != 0:
            raise RuntimeError('ffmpeg failed: ' + message)
    except Exception:
        if ffmpeg.stdin and not ffmpeg.stdin.closed:
            ffmpeg.stdin.close()
        ffmpeg.wait()
        raise
    summary = {}
    for name, item in metrics.items():
        values = item['pixel_errors']
        summary[name] = {'mean_absolute_rgb_error_0_255': float(np.mean(values)),
                         'maximum_frame_mean_rgb_error_0_255': max(values),
                         'pixel_exact_frames': sum(value == 0 for value in values),
                         'source_max_abs_timestamp_error_s': max(item['source_time_errors']),
                         'replay_max_abs_timestamp_error_s': max(item['replay_time_errors']),
                         'source_replay_max_location_component_error_m': max(item['location_errors']),
                         'source_replay_max_orientation_basis_component_error': max(item['basis_errors'])}
    return {'scope': 'controlled six-camera source and replay observations; not a benchmark checkpoint',
            'frames_per_camera': len(source['frames']),
            'prefix_frames': sum(row['phase'] == 'prefix' for row in source['frames']),
            'continuation_frames': sum(row['phase'] == 'continuation' for row in source['frames']),
            'continuation_candidate_frame': candidate_frame,
            'synthetic_trigger': trigger,
            'decoded_and_digest_verified_images': len(source['frames']) * len(NAMES) * 2,
            'vad_agent_sha256': run['vad_camera_agent_sha256'], 'cameras': summary,
            'video': str(video_path), 'video_sha256': hashlib.sha256(video_path.read_bytes()).hexdigest(),
            'limitations': ['camera metadata and images do not establish hidden sensor or simulator state',
                'frame correspondence uses CARLA-reported IDs and relative world times',
                'the controlled synthetic scene is not a benchmark event; this image audit does not validate a policy',
                'this image audit does not validate GNSS, IMU, model preprocessing or training labels']}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir', type=Path, required=True)
    parser.add_argument('--video', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    result = compare(args.run_dir, args.video)
    with args.output.open('x') as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
