#!/usr/bin/env python3
"""Check CARLA RGB frame labels against a controlled visible actor marker."""
import argparse
import json
import math
from pathlib import Path
import random
import subprocess
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla
import cv2
import numpy as np
from feedback_pipeline.camera_marker_check import analyze
from feedback_pipeline.controlled_camera_capture import ControlledCameraCapture
from scripts.compare_controlled_camera_frames import read_image


def vector(value):
    return [value.x, value.y, value.z]


def pose(value):
    return {'location': vector(value.location), 'rotation': [value.rotation.pitch, value.rotation.yaw, value.rotation.roll]}


def write_video(path, frames, expected, analysis):
    result = {row['index']: row['predicted'] for row in analysis['frames']}
    ffmpeg = subprocess.Popen(['ffmpeg', '-hide_banner', '-loglevel', 'error', '-f', 'rawvideo',
        '-pix_fmt', 'bgr24', '-s', '640x360', '-r', '20', '-i', '-', '-an', '-c:v', 'libx264',
        '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(path)], stdin=subprocess.PIPE, stderr=subprocess.PIPE)
    try:
        for i, image in enumerate(frames):
            image = image.copy()
            label = 'tick {} commanded {} detected {}'.format(i + 1, expected[i], result.get(i, 'calibration'))
            cv2.putText(image, label, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, .55, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(image, label, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, .55, (255, 255, 255), 2, cv2.LINE_AA)
            ffmpeg.stdin.write(image.tobytes())
        ffmpeg.stdin.close()
        message = ffmpeg.stderr.read().decode('utf-8', errors='replace')
        if ffmpeg.wait() != 0:
            raise RuntimeError('ffmpeg failed: ' + message)
    except Exception:
        if not ffmpeg.stdin.closed:
            ffmpeg.stdin.close()
        ffmpeg.wait()
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--sequence-seed', type=int, default=42, help='seed for the marker position sequence')
    parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=False)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(120)
    original_settings = client.get_world().get_settings()
    world, anchor, marker, cameras = None, None, None, None
    timeline = []
    report = {'scope': 'controlled static-camera binary visual marker; not a benchmark checkpoint', 'failure': None,
              'sequence_seed': args.sequence_seed,
              'limitations': ['camera parent is stationary; moving-camera metadata is not tested',
                  'classifier uses calibrated visual templates and can be ambiguous',
                  'reported transforms are sampled actor API values, not an atomic server snapshot',
                  'one synthetic scene cannot establish full sensor or simulator determinism']}
    try:
        settings = client.get_world().get_settings()
        settings.synchronous_mode, settings.fixed_delta_seconds = True, .05
        client.get_world().apply_settings(settings)
        world = client.load_world('Town02', reset_settings=False)
        world.set_weather(carla.WeatherParameters.ClearNoon)
        origin = world.get_map().get_spawn_points()[0]
        anchor = world.try_spawn_actor(world.get_blueprint_library().find('vehicle.audi.tt'), origin)
        if anchor is None:
            raise RuntimeError('could not spawn fixed camera parent')
        anchor.set_simulate_physics(False)
        yaw = math.radians(origin.rotation.yaw)
        forward = (math.cos(yaw), math.sin(yaw))
        right = (-math.sin(yaw), math.cos(yaw))
        marker_transforms = []
        for side in (-3.5, 3.5):
            marker_transforms.append(carla.Transform(carla.Location(
                x=origin.location.x - 3. * forward[0] + side * right[0],
                y=origin.location.y - 3. * forward[1] + side * right[1], z=origin.location.z), origin.rotation))
        bp = world.get_blueprint_library().find('vehicle.audi.tt')
        if bp.has_attribute('color'):
            bp.set_attribute('color', '255,0,0')
        marker = world.try_spawn_actor(bp, marker_transforms[0])
        if marker is None:
            raise RuntimeError('could not spawn visual marker')
        marker.set_simulate_physics(False)
        cameras = ControlledCameraCapture(world, anchor, carla, args.output_dir / 'cameras', capture_metadata=True)
        for _ in range(5):
            world.tick()
        rng = random.Random(args.sequence_seed)
        sequence = [0]*6 + [1]*6 + [rng.randrange(2) for _ in range(48)]
        for bit in sequence:
            before = world.get_snapshot().frame
            response = client.apply_batch_sync([carla.command.ApplyTransform(marker.id, marker_transforms[bit])], False)
            if len(response) != 1 or response[0].error or world.get_snapshot().frame != before:
                raise RuntimeError('marker transform batch failed or advanced the world')
            tick = world.tick()
            snapshot = world.get_snapshot()
            if snapshot.frame != tick or tick != before + 1:
                raise RuntimeError('unexpected marker tick')
            marker_pose = marker.get_transform()
            if marker_pose.location.distance(marker_transforms[bit].location) > .01:
                raise RuntimeError('marker observed position differs from requested position')
            observed_cameras = {name: pose(sensor.get_transform()) for name, sensor in cameras.sensors.items()}
            cameras.observe(snapshot, 'continuation')
            timeline.append({'frame': tick, 'bit': bit, 'elapsed_seconds': snapshot.timestamp.elapsed_seconds,
                             'marker_transform': pose(marker_pose), 'observed_camera_transforms': observed_cameras})
        manifest = cameras.finish()
        cameras = None
        (args.output_dir / 'timeline.json').write_text(json.dumps(timeline, indent=2, allow_nan=False) + '\n')
        images = [read_image(args.output_dir / 'cameras', row['images']['overhead']) for row in manifest['frames']]
        analysis = analyze(images, sequence)
        time_errors, position_errors, rotation_errors = {}, {}, {}
        for name in ('front', 'overhead'):
            time_errors[name], position_errors[name], rotation_errors[name] = [], [], []
            for row, frame in zip(timeline, manifest['frames']):
                metadata = frame['images'][name]['measurement_metadata']
                observed = row['observed_camera_transforms'][name]
                time_errors[name].append(metadata['timestamp'] - row['elapsed_seconds'])
                position_errors[name].append(max(abs(a-b) for a,b in zip(metadata['location'], observed['location'])))
                rotation_errors[name].append(max(abs(a-b) for a,b in zip(metadata['rotation'], observed['rotation'])))
        video = args.output_dir / 'marker_observations.mp4'
        write_video(video, images, sequence, analysis)
        report.update(ticks=len(timeline), target_camera_frames=len(manifest['frames']), marker_analysis=analysis,
                      sensor_timestamp_minus_world_seconds={name: {'min': min(values), 'max': max(values)}
                                                            for name, values in time_errors.items()},
                      sensor_transform_max_abs_error={name: {'location_m': max(position_errors[name]),
                                                             'rotation_degrees': max(rotation_errors[name])}
                                                      for name in time_errors}, video=str(video))
    except Exception as exc:
        report['failure'] = {'type': type(exc).__name__, 'message': str(exc)}
        raise
    finally:
        try:
            if cameras is not None:
                cameras.close()
            for actor in (marker, anchor):
                if actor is not None and actor.is_alive:
                    actor.destroy()
            client.get_world().apply_settings(original_settings)
        finally:
            (args.output_dir / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print(json.dumps({key: value for key, value in report.items() if key != 'marker_analysis'}, indent=2))
    print(json.dumps({key: value for key, value in analysis.items() if key != 'frames'}, indent=2))


if __name__ == '__main__':
    main()
