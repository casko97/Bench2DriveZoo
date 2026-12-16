#!/usr/bin/env python3
"""Render recorded benchmark camera footage from a saved event window."""
import argparse
import subprocess
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.readonly_store import ReadOnlyFeedbackStore
from feedback_pipeline.benchmark_window_audit import audit_benchmark_window

CAMERAS = ('CAM_FRONT_LEFT', 'CAM_FRONT', 'CAM_FRONT_RIGHT',
           'CAM_BACK_LEFT', 'CAM_BACK', 'CAM_BACK_RIGHT')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--feedback-data', required=True)
    parser.add_argument('--anchor', required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--layout', choices=('six', 'front'), default='six')
    parser.add_argument('--preflight-candidate', action='store_true',
                        help='mark the real event and its recorded diagnostic preflight candidate')
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    with ReadOnlyFeedbackStore(args.feedback_data) as store:
        anchor = store.get(args.anchor)
        if anchor.kind != 'anchor':
            raise ValueError('expected an anchor')
        trigger = store.get(anchor.trigger_id)
        if trigger.trigger_type != 'collision' and not args.preflight_candidate:
            raise ValueError('expected a collision trigger')
        if args.preflight_candidate and trigger.trigger_type not in ('collision', 'outside_route_lanes_infraction', 'stuck'):
            raise ValueError('expected a collision or lane trigger')
        matches = [store.get(key) for key in store.list_ids('event_window')]
        matches = [window for window in matches if window.trigger_id == trigger.id]
        if len(matches) != 1 or matches[0].status != 'complete':
            raise ValueError('expected one complete window')
        frames = [store.get(key) for key in matches[0].frame_ids]
        if len(frames) < 2 or any(b.frame_number != a.frame_number + 1
                                  for a, b in zip(frames, frames[1:])):
            raise ValueError('window must have consecutive frames')
        delta = frames[1].simulation_time_seconds - frames[0].simulation_time_seconds
        if delta <= 0 or any(abs((b.simulation_time_seconds - a.simulation_time_seconds) - delta) > 1e-5
                             for a, b in zip(frames, frames[1:])):
            raise ValueError('window must have a constant positive frame interval')
        anchors = [f for f in frames if f.id == anchor.frame_id]
        triggers = [f for f in frames if f.id == trigger.frame_id]
        if len(anchors) != 1 or len(triggers) != 1:
            raise ValueError('anchor and trigger must be in the window')
        reference = anchors[0]
        coverage_label = None
        if args.preflight_candidate:
            coverage = audit_benchmark_window(store, args.anchor).get('preflight_candidate_window')
            if not isinstance(coverage, dict) or type(coverage.get('frame')) is not int:
                raise ValueError('no valid recorded preflight candidate in the event window')
            selected = [frame for frame in frames if frame.frame_number == coverage['frame']]
            if len(selected) != 1:
                raise ValueError('preflight candidate frame is missing or ambiguous')
            reference = selected[0]
            coverage_label = 'DIAGNOSTIC; NO CHECKPOINT'
        size = (960, 360) if args.layout == 'six' else (1600, 900)
        selected = CAMERAS if args.layout == 'six' else ('CAM_FRONT',)
        process = subprocess.Popen(['ffmpeg', '-v', 'error', '-n', '-f', 'rawvideo',
            '-pix_fmt', 'bgr24', '-s', '{}x{}'.format(*size), '-r', str(1.0 / delta), '-i', '-',
            '-c:v', 'libx264', '-preset', 'medium', '-crf', '18', '-pix_fmt', 'yuv420p',
            '-movflags', '+faststart', '-an', str(args.output)], stdin=subprocess.PIPE)
        try:
            for frame in frames:
                tiles = []
                for camera in selected:
                    if frame.metadata.get('sensor_frames', {}).get(camera) != frame.frame_number:
                        raise ValueError('camera frame is missing or out of sync: ' + camera)
                    image = cv2.imdecode(np.frombuffer(store.read_artifact(frame.artifacts[camera]),
                                                       dtype=np.uint8), cv2.IMREAD_COLOR)
                    if image is None:
                        raise ValueError('cannot decode camera ' + camera)
                    image = cv2.resize(image, (320, 180) if args.layout == 'six' else size,
                                       interpolation=cv2.INTER_AREA)
                    if args.layout == 'six':
                        cv2.rectangle(image, (0, 0), (319, 20), (0, 0, 0), -1)
                        cv2.putText(image, camera, (4, 15), cv2.FONT_HERSHEY_SIMPLEX, .4, (255, 255, 255), 1)
                    tiles.append(image)
                canvas = np.vstack((np.hstack(tiles[:3]), np.hstack(tiles[3:]))) if args.layout == 'six' else tiles[0]
                label = 'VAD | {} {:+.2f}s | {} {:+.2f}s'.format(
                    'candidate' if args.preflight_candidate else 'anchor',
                    frame.simulation_time_seconds - reference.simulation_time_seconds,
                    'event' if args.preflight_candidate else 'collision',
                    frame.simulation_time_seconds - triggers[0].simulation_time_seconds)
                cv2.rectangle(canvas, (0, size[1] - 23), (480, size[1] - 1), (0, 0, 0), -1)
                cv2.putText(canvas, label, (4, size[1] - 7), cv2.FONT_HERSHEY_SIMPLEX, .43, (255, 255, 255), 1)
                if coverage_label:
                    cv2.rectangle(canvas, (0, 0), (250, 20), (0, 0, 0), -1)
                    cv2.putText(canvas, coverage_label, (4, 15), cv2.FONT_HERSHEY_SIMPLEX, .4, (0, 220, 255), 1)
                    if frame.frame_number == reference.frame_number:
                        cv2.putText(canvas, 'CANDIDATE', (255, 15), cv2.FONT_HERSHEY_SIMPLEX, .4, (0, 220, 255), 1)
                process.stdin.write(canvas.tobytes())
        finally:
            process.stdin.close()
            result = process.wait()
        if result:
            raise RuntimeError('ffmpeg exited with status {}'.format(result))
    print('Rendered {} frames to {}'.format(len(frames), args.output))


if __name__ == '__main__':
    main()
