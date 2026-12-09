#!/usr/bin/env python3
"""Audit and render synchronized source/replay camera images from a controlled run."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import cv2
import numpy as np


NAMES = ('front', 'overhead')


def load_manifest(directory):
    value = json.loads((directory / 'manifest.json').read_text())
    if (value.get('scope') != 'controlled camera observations, not a sensor checkpoint' or
            value.get('width') != 640 or value.get('height') != 360 or
            set(value.get('cameras', {})) != set(NAMES) or not value.get('frames')):
        raise ValueError('unsupported camera manifest')
    frames = value['frames']
    for i, row in enumerate(frames):
        if (type(row.get('frame')) is not int or row.get('phase') not in ('prefix', 'continuation') or
                set(row.get('images', {})) != set(NAMES) or
                (i and row['frame'] != frames[i-1]['frame'] + 1)):
            raise ValueError('invalid camera frame sequence')
    return value


def read_image(directory, info, size=(640, 360)):
    if not isinstance(info, dict) or set(info) not in ({'path', 'sha256'}, {'path', 'sha256', 'measurement_metadata'}):
        raise ValueError('invalid image reference')
    path = (directory / info['path']).resolve()
    try:
        path.relative_to(directory.resolve())
    except ValueError as exc:
        raise ValueError('image path escapes camera directory') from exc
    content = path.read_bytes()
    if hashlib.sha256(content).hexdigest() != info['sha256']:
        raise ValueError('camera image digest mismatch')
    image = cv2.imdecode(np.frombuffer(content, dtype=np.uint8), cv2.IMREAD_COLOR)
    if image is None or image.shape != (size[1], size[0], 3):
        raise ValueError('invalid camera image dimensions')
    return image


def compare(source_dir, replay_dir, video_path, markers=None, max_frames=None, replay_policy_start=None):
    source, replay = load_manifest(source_dir), load_manifest(replay_dir)
    if (source['cameras'] != replay['cameras'] or source['fov'] != replay['fov'] or
            source['sensor_tick'] != replay['sensor_tick']):
        raise ValueError('camera configurations or frame counts differ')
    if max_frames is None:
        if len(source['frames']) != len(replay['frames']):
            raise ValueError('camera configurations or frame counts differ')
        max_frames = len(source['frames'])
    if (type(max_frames) is not int or max_frames < 1 or
            max_frames > min(len(source['frames']), len(replay['frames'])) or
            (replay_policy_start is not None and (type(replay_policy_start) is not int or
                                                   not 0 <= replay_policy_start < max_frames))):
        raise ValueError('invalid camera comparison window')
    source['frames'], replay['frames'] = source['frames'][:max_frames], replay['frames'][:max_frames]
    first_a, first_b = source['frames'][0]['elapsed_seconds'], replay['frames'][0]['elapsed_seconds']
    if video_path.exists():
        raise FileExistsError(video_path)
    markers = {} if markers is None else markers
    if (not isinstance(markers, dict) or any(type(index) is not int or not 0 <= index < len(source['frames']) or
            not isinstance(label, str) or not label or len(label) > 80 for index, label in markers.items())):
        raise ValueError('invalid camera comparison markers')
    args = ['ffmpeg', '-hide_banner', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24',
            '-s', '1280x720', '-r', '20', '-i', '-', '-an', '-c:v', 'libx264', '-pix_fmt', 'yuv420p',
            '-movflags', '+faststart', str(video_path)]
    process = subprocess.Popen(args, stdin=subprocess.PIPE, stderr=subprocess.PIPE)
    errors = {name: [] for name in NAMES}
    try:
        for index, (a, b) in enumerate(zip(source['frames'], replay['frames'])):
            if ((replay_policy_start is None or index < replay_policy_start) and a['phase'] != b['phase'] or
                    abs((a['elapsed_seconds'] - first_a) - (b['elapsed_seconds'] - first_b)) > 1e-4):
                raise ValueError('camera phase or relative timestamps differ')
            panels = {}
            for name in NAMES:
                left, right = read_image(source_dir, a['images'][name]), read_image(replay_dir, b['images'][name])
                errors[name].append(float(np.abs(left.astype(np.int16) - right.astype(np.int16)).mean()))
                replay_label = 'PDM-LITE' if replay_policy_start is not None and index >= replay_policy_start else 'RECONSTRUCTED'
                for title, image in (('SOURCE', left), (replay_label, right)):
                    label = '{} {}  {} {}'.format(title, name, a['phase'], index + 1)
                    cv2.putText(image, label, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, .65, (0, 0, 0), 4, cv2.LINE_AA)
                    cv2.putText(image, label, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, .65, (255, 255, 255), 2, cv2.LINE_AA)
                panels[name] = np.hstack((left, right))
            image = np.vstack((panels['front'], panels['overhead']))
            labels = [label for start, label in markers.items() if start <= index < start + 5]
            for offset, label in enumerate(labels):
                (width, _), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, .7, 2)
                x, y = max(0, (image.shape[1] - width) // 2), 340 + offset * 28
                cv2.putText(image, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 0, 0), 5, cv2.LINE_AA)
                cv2.putText(image, label, (x, y), cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 255, 255), 2, cv2.LINE_AA)
            process.stdin.write(image.tobytes())
        process.stdin.close()
        message = process.stderr.read().decode('utf-8', errors='replace')
        if process.wait() != 0:
            raise RuntimeError('ffmpeg failed: ' + message)
    except Exception:
        if process.stdin and not process.stdin.closed:
            process.stdin.close()
        process.wait()
        raise
    return {'scope': 'controlled captured RGB images; not sensor state reconstruction',
            'frames_per_camera': len(source['frames']),
            'prefix_frames': sum(row['phase'] == 'prefix' for row in source['frames']),
            'continuation_frames': sum(row['phase'] == 'continuation' for row in source['frames']),
            'camera_mean_absolute_rgb_error_0_255': {name: {'mean': float(np.mean(values)),
                'maximum_frame_mean': max(values), 'exact_frames': sum(v == 0 for v in values)}
                for name, values in errors.items()},
            'video': str(video_path), 'video_sha256': hashlib.sha256(video_path.read_bytes()).hexdigest(),
            'limitations': ['camera callbacks and reattachment are not restored sensor internals',
                'reported camera frame IDs are not independently verified capture-time associations',
                'image comparison does not establish hidden simulator, scenario or policy state',
                'relative frame correspondence is not a full benchmark event replay']}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source', type=Path, required=True)
    p.add_argument('--replay', type=Path, required=True)
    p.add_argument('--video', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    result = compare(args.source, args.replay, args.video)
    with args.output.open('x') as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
