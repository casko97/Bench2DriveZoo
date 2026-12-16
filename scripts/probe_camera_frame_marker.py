#!/usr/bin/env python3
"""Check CARLA RGB frame labels against a controlled visible actor marker."""
import argparse
import json
import math
from pathlib import Path
import random
import subprocess
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla
import cv2
import numpy as np
from feedback_pipeline.camera_marker_check import (analyze, angular_difference_degrees, expected_sensor_location,
                                                   expected_sensor_axes, rotation_axes)
from feedback_pipeline.controlled_camera_capture import CAMERAS, ControlledCameraCapture, default_camera_configs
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
            image = cv2.resize(image, (640, 360))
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
    parser.add_argument('--moving-camera', action='store_true', help='move the camera parent on every recorded tick')
    parser.add_argument('--step-distance', type=float, default=.1, help='camera-parent displacement per recorded tick in metres')
    parser.add_argument('--turn-degrees-per-tick', type=float, default=0., help='scripted parent yaw change per tick')
    parser.add_argument('--vad-rig-manifest', type=Path,
                        help='use six recorded VAD camera configurations and a front-visible marker')
    parser.add_argument('--async-capture', action='store_true',
                        help='advance without waiting for each frame callback, with bounded writer backpressure')
    parser.add_argument('--async-max-inflight', type=int, default=2,
                        help='maximum target frames advanced without waiting for callbacks')
    parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    args = parser.parse_args()
    if not math.isfinite(args.step_distance) or not 0 < args.step_distance <= .25:
        parser.error('--step-distance must be in (0, 0.25] metres')
    if not math.isfinite(args.turn_degrees_per_tick) or abs(args.turn_degrees_per_tick) > 2.:
        parser.error('--turn-degrees-per-tick must be between -2 and 2')
    if args.turn_degrees_per_tick and not args.moving_camera:
        parser.error('--turn-degrees-per-tick requires --moving-camera')
    if not 2 <= args.async_max_inflight <= 4:
        parser.error('--async-max-inflight must be between 2 and 4')
    args.output_dir.mkdir(parents=True, exist_ok=False)
    camera_configs = default_camera_configs()
    if args.vad_rig_manifest:
        configs = json.loads(args.vad_rig_manifest.read_text())['camera_specs']
        camera_configs = {}
        for item in configs:
            if not item['id'].startswith('CAM_'):
                raise ValueError('unsupported camera name')
            name = item['id'][4:].lower()
            camera_configs[name] = {'pose': {key: item[key] for key in ('x', 'y', 'z', 'pitch', 'yaw', 'roll')},
                                    'width': item['width'], 'height': item['height'], 'fov': item['fov'],
                                    'sensor_tick': .05}
        if set(camera_configs) != {'front', 'front_left', 'front_right', 'back', 'back_left', 'back_right'}:
            raise ValueError('VAD rig must contain exactly six distinct cameras')
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(120)
    original_settings = client.get_world().get_settings()
    world, anchor, marker, cameras = None, None, None, None
    timeline = []
    report = {'scope': 'controlled binary visual marker; not a benchmark checkpoint', 'failure': None,
              'sequence_seed': args.sequence_seed, 'moving_camera': args.moving_camera,
              'step_distance_m': args.step_distance if args.moving_camera else 0.,
              'turn_degrees_per_tick': args.turn_degrees_per_tick,
              'camera_rig': 'vad_six_camera' if args.vad_rig_manifest else 'front_and_overhead',
              'visual_camera': 'front' if args.vad_rig_manifest else 'overhead',
              'async_capture': args.async_capture,
              'async_max_inflight': args.async_max_inflight if args.async_capture else None,
              'limitations': ['scripted camera-parent teleports do not represent a driving policy',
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
        def transforms(tick_count):
            turn = math.radians(args.turn_degrees_per_tick) * tick_count
            distance = args.step_distance * tick_count
            if args.turn_degrees_per_tick:
                radius = args.step_distance / math.radians(args.turn_degrees_per_tick)
                dx = radius * (math.sin(yaw + turn) - math.sin(yaw))
                dy = radius * (math.cos(yaw) - math.cos(yaw + turn))
            else:
                dx, dy = distance * math.cos(yaw), distance * math.sin(yaw)
            heading = yaw + turn
            forward = (math.cos(heading), math.sin(heading))
            right = (-math.sin(heading), math.cos(heading))
            rotation = carla.Rotation(pitch=origin.rotation.pitch, yaw=origin.rotation.yaw + math.degrees(turn),
                                      roll=origin.rotation.roll)
            parent = carla.Transform(carla.Location(x=origin.location.x + dx, y=origin.location.y + dy,
                                                    z=origin.location.z), rotation)
            ahead, lateral = (10., 2.5) if args.vad_rig_manifest else (-3., 3.5)
            markers = [carla.Transform(carla.Location(
                x=parent.location.x + ahead * forward[0] + side * right[0],
                y=parent.location.y + ahead * forward[1] + side * right[1], z=origin.location.z), rotation)
                for side in (-lateral, lateral)]
            return parent, markers
        _, marker_transforms = transforms(0.)
        bp = world.get_blueprint_library().find('vehicle.audi.tt')
        if bp.has_attribute('color'):
            bp.set_attribute('color', '255,0,0')
        marker = world.try_spawn_actor(bp, marker_transforms[0])
        if marker is None:
            raise RuntimeError('could not spawn visual marker')
        marker.set_simulate_physics(False)
        cameras = ControlledCameraCapture(world, anchor, carla, args.output_dir / 'cameras', capture_metadata=True,
                                          camera_configs=camera_configs if args.vad_rig_manifest else None,
                                          capture_arrival_time=args.async_capture)
        for _ in range(5):
            world.tick()
        rng = random.Random(args.sequence_seed)
        sequence = [0]*6 + [1]*6 + [rng.randrange(2) for _ in range(48)]
        for index, bit in enumerate(sequence):
            if args.async_capture:
                cameras.wait_capacity()
            before = world.get_snapshot().frame
            parent_transform, marker_transforms = transforms(index + 1 if args.moving_camera else 0)
            commands = [carla.command.ApplyTransform(marker.id, marker_transforms[bit])]
            if args.moving_camera:
                commands.insert(0, carla.command.ApplyTransform(anchor.id, parent_transform))
            response = client.apply_batch_sync(commands, False)
            if len(response) != len(commands) or any(row.error for row in response) or world.get_snapshot().frame != before:
                raise RuntimeError('marker transform batch failed or advanced the world')
            tick = world.tick()
            tick_completed_ns = time.monotonic_ns()
            snapshot = world.get_snapshot()
            if snapshot.frame != tick or tick != before + 1:
                raise RuntimeError('unexpected marker tick')
            marker_pose = marker.get_transform()
            if marker_pose.location.distance(marker_transforms[bit].location) > .01:
                raise RuntimeError('marker observed position differs from requested position')
            parent_pose = anchor.get_transform()
            if parent_pose.location.distance(parent_transform.location) > .01:
                raise RuntimeError('camera parent observed position differs from requested position')
            parent_yaw_error = angular_difference_degrees(parent_pose.rotation.yaw, parent_transform.rotation.yaw)
            marker_yaw_error = angular_difference_degrees(marker_pose.rotation.yaw, marker_transforms[bit].rotation.yaw)
            if parent_yaw_error > .01 or marker_yaw_error > .01:
                raise RuntimeError('camera parent or marker yaw differs from requested yaw')
            observed_cameras = {name: pose(sensor.get_transform()) for name, sensor in cameras.sensors.items()}
            cameras.observe(snapshot, 'continuation', wait_for_frame=not args.async_capture)
            timeline.append({'frame': tick, 'bit': bit, 'elapsed_seconds': snapshot.timestamp.elapsed_seconds,
                             'tick_completed_monotonic_ns': tick_completed_ns,
                             'marker_transform': pose(marker_pose), 'parent_transform': pose(parent_pose),
                             'parent_yaw_error_degrees': parent_yaw_error, 'marker_yaw_error_degrees': marker_yaw_error,
                             'observed_camera_transforms': observed_cameras})
            if args.async_capture and len(timeline) >= args.async_max_inflight:
                cameras.wait_received(timeline[-args.async_max_inflight]['frame'])
        if args.async_capture:
            for _ in range(3):
                cameras.wait_capacity()
                world.tick()
        manifest = cameras.finish(post_sequence_flush_ticks=3 if args.async_capture else 0)
        cameras = None
        (args.output_dir / 'timeline.json').write_text(json.dumps(timeline, indent=2, allow_nan=False) + '\n')
        visual_camera = 'front' if args.vad_rig_manifest else 'overhead'
        size = (camera_configs[visual_camera]['width'], camera_configs[visual_camera]['height'])
        images = [cv2.resize(read_image(args.output_dir / 'cameras', row['images'][visual_camera], size=size), (640, 360))
                  for row in manifest['frames']]
        analysis = analyze(images, sequence, red_marker_only=args.moving_camera or bool(args.vad_rig_manifest))
        time_errors, position_errors, rotation_errors, commanded_position_errors, basis_errors = {}, {}, {}, {}, {}
        for name in camera_configs:
            time_errors[name], position_errors[name], rotation_errors[name] = [], [], []
            commanded_position_errors[name] = []
            basis_errors[name] = []
            for row, frame in zip(timeline, manifest['frames']):
                metadata = frame['images'][name]['measurement_metadata']
                observed = row['observed_camera_transforms'][name]
                time_errors[name].append(metadata['timestamp'] - row['elapsed_seconds'])
                position_errors[name].append(max(abs(a-b) for a,b in zip(metadata['location'], observed['location'])))
                rotation_errors[name].append(max(abs(a-b) for a,b in zip(metadata['rotation'], observed['rotation'])))
                expected_location = expected_sensor_location(row['parent_transform'], camera_configs[name]['pose'])
                commanded_position_errors[name].append(max(abs(a-b) for a,b in zip(metadata['location'], expected_location)))
                actual_axes = rotation_axes(metadata['rotation'])
                expected_axes = expected_sensor_axes(row['parent_transform'], camera_configs[name]['pose'])
                basis_errors[name].append(max(abs(a-b) for axis_a, axis_b in zip(actual_axes, expected_axes)
                                               for a, b in zip(axis_a, axis_b)))
        video = args.output_dir / 'marker_observations.mp4'
        write_video(video, images, sequence, analysis)
        report.update(ticks=len(timeline), target_camera_frames=len(manifest['frames']), marker_analysis=analysis,
                      visual_marker_same_frame_passed=(analysis['scored_frames'] > 0 and
                          analysis['unambiguous_frames'] == analysis['scored_frames'] and
                          analysis['same_frame_matches'] == analysis['scored_frames']),
                      sensor_timestamp_minus_world_seconds={name: {'min': min(values), 'max': max(values)}
                                                            for name, values in time_errors.items()},
                      sensor_transform_max_abs_error={name: {'location_m': max(position_errors[name]),
                                                             'rotation_degrees': max(rotation_errors[name])}
                                                      for name in time_errors},
                      sensor_location_max_error_from_parent_m={name: max(values) for name, values in commanded_position_errors.items()},
                      sensor_orientation_max_basis_error={name: max(values) for name, values in basis_errors.items()},
                      parent_max_yaw_error_degrees=max(row['parent_yaw_error_degrees'] for row in timeline),
                      marker_max_yaw_error_degrees=max(row['marker_yaw_error_degrees'] for row in timeline),
                      parent_displacement_m=math.dist(timeline[0]['parent_transform']['location'],
                                                      timeline[-1]['parent_transform']['location']),
                      parent_total_yaw_change_degrees=args.turn_degrees_per_tick * (len(timeline) - 1), video=str(video))
        if args.async_capture:
            report['callbacks_after_next_tick_counts'] = {
                name: sum(frame['images'][name]['measurement_metadata']['arrival_monotonic_ns'] >
                          timeline[index + 1]['tick_completed_monotonic_ns']
                          for index, frame in enumerate(manifest['frames'][:-1]))
                for name in camera_configs}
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
