#!/usr/bin/env python3
"""Check six VAD camera streams with independent controlled visual markers."""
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
from feedback_pipeline.camera_marker_check import (analyze, angular_difference_degrees, expected_sensor_axes,
                                                   expected_sensor_location, rotation_axes)
from feedback_pipeline.controlled_camera_capture import ControlledCameraCapture
from feedback_pipeline.vad_camera_marker import load_vad_cameras, NAMES
from scripts.compare_controlled_camera_frames import read_image


def pose(value):
    return {'location': [value.location.x, value.location.y, value.location.z],
            'rotation': [value.rotation.pitch, value.rotation.yaw, value.rotation.roll]}


def video(path, images, bits, analyses):
    by_camera = {name: {r['index']: r['predicted'] for r in analyses[name]['frames']} for name in NAMES}
    ffmpeg = subprocess.Popen(['ffmpeg', '-hide_banner', '-loglevel', 'error', '-f', 'rawvideo',
        '-pix_fmt', 'bgr24', '-s', '1440x540', '-r', '20', '-i', '-', '-an', '-c:v', 'libx264',
        '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(path)], stdin=subprocess.PIPE, stderr=subprocess.PIPE)
    try:
        for index, bit in enumerate(bits):
            panels = []
            for name in NAMES:
                image = images[name][index].copy()
                label = '{} tick {} expected {} seen {}'.format(name, index + 1, bit, by_camera[name].get(index, 'cal'))
                cv2.putText(image, label, (5, 20), cv2.FONT_HERSHEY_SIMPLEX, .43, (0, 0, 0), 3, cv2.LINE_AA)
                cv2.putText(image, label, (5, 20), cv2.FONT_HERSHEY_SIMPLEX, .43, (255, 255, 255), 1, cv2.LINE_AA)
                panels.append(image)
            ffmpeg.stdin.write(np.vstack((np.hstack(panels[:3]), np.hstack(panels[3:]))).tobytes())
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
    parser.add_argument('--sequence-seed', type=int, default=42)
    parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    configs, source_hash = load_vad_cameras(root / 'team_code/vad_b2d_agent.py')
    args.output_dir.mkdir(parents=True, exist_ok=False)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(120)
    original_settings = client.get_world().get_settings()
    world, anchor, cameras, markers, timeline = None, None, None, {}, []
    report = {'scope': 'controlled six VAD RGB cameras and visual markers; not a benchmark checkpoint',
              'failure': None, 'sequence_seed': args.sequence_seed, 'vad_agent_sha256': source_hash,
              'limitations': ['scripted physics-disabled parent and markers, no VAD inference or policy rollout',
                  'marker images are resized for classification; saved PNGs retain the full camera resolution',
                  'the six markers can appear in more than one view; classification does not isolate a unique actor',
                  'observed actor transforms are sampled API values, not an atomic server snapshot',
                  'one synthetic scene cannot validate full sensor or simulator determinism']}
    try:
        settings = client.get_world().get_settings()
        settings.synchronous_mode, settings.fixed_delta_seconds = True, .05
        client.get_world().apply_settings(settings)
        world = client.load_world('Town02', reset_settings=False)
        world.set_weather(carla.WeatherParameters.ClearNoon)
        points = world.get_map().get_spawn_points()
        origin = points[0]
        anchor = world.try_spawn_actor(world.get_blueprint_library().find('vehicle.audi.tt'), origin)
        if anchor is None:
            raise RuntimeError('could not spawn camera parent')
        anchor.set_simulate_physics(False)
        blueprint = world.get_blueprint_library().find('vehicle.audi.tt')
        if blueprint.has_attribute('color'):
            blueprint.set_attribute('color', '255,0,0')
        used = []
        for name in NAMES:
            actor = None
            for point in points:
                if point.location.distance(origin.location) < 40 or any(point.location.distance(other) < 12 for other in used):
                    continue
                actor = world.try_spawn_actor(blueprint, point)
                if actor is not None:
                    used.append(point.location)
                    break
            if actor is None:
                raise RuntimeError('could not spawn marker ' + name)
            actor.set_simulate_physics(False)
            markers[name] = actor
        cameras = ControlledCameraCapture(world, anchor, carla, args.output_dir / 'cameras',
                                          capture_metadata=True, camera_configs=configs)
        actual_attributes = {}
        for name, sensor in cameras.sensors.items():
            attrs = sensor.attributes
            fields = ('image_size_x', 'image_size_y', 'fov', 'sensor_tick')
            if any(field not in attrs for field in fields):
                raise RuntimeError('missing camera attributes: ' + name)
            actual_attributes[name] = {field: attrs[field] for field in fields}
            spec = configs[name]
            if (int(attrs['image_size_x']) != spec['width'] or int(attrs['image_size_y']) != spec['height'] or
                    float(attrs['fov']) != spec['fov'] or float(attrs['sensor_tick']) != spec['sensor_tick']):
                raise RuntimeError('camera actor attributes differ from VAD configuration: ' + name)
        for _ in range(5):
            world.tick()
        rng = random.Random(args.sequence_seed)
        sequence = [0]*6 + [1]*6 + [rng.randrange(2) for _ in range(24)]
        yaw0, turn_step, step = math.radians(origin.rotation.yaw), math.radians(.4), .1
        for index, bit in enumerate(sequence):
            before = world.get_snapshot().frame
            theta = turn_step * (index + 1)
            radius = step / turn_step
            heading = yaw0 + theta
            parent = carla.Transform(carla.Location(x=origin.location.x + radius * (math.sin(heading) - math.sin(yaw0)),
                y=origin.location.y + radius * (math.cos(yaw0) - math.cos(heading)), z=origin.location.z),
                carla.Rotation(pitch=origin.rotation.pitch, yaw=origin.rotation.yaw + math.degrees(theta), roll=origin.rotation.roll))
            parent_values = pose(parent)
            commands = [carla.command.ApplyTransform(anchor.id, parent)]
            requested = {}
            for name in NAMES:
                spec = configs[name]['pose']
                camera_location = expected_sensor_location(parent_values, spec)
                camera_heading = heading + math.radians(spec['yaw'])
                side = -1.5 if bit == 0 else 1.5
                marker_position = carla.Location(x=camera_location[0] + 8. * math.cos(camera_heading) - side * math.sin(camera_heading),
                    y=camera_location[1] + 8. * math.sin(camera_heading) + side * math.cos(camera_heading), z=origin.location.z)
                transform = carla.Transform(marker_position, carla.Rotation(yaw=math.degrees(camera_heading)))
                requested[name] = transform
                commands.append(carla.command.ApplyTransform(markers[name].id, transform))
            response = client.apply_batch_sync(commands, False)
            if len(response) != len(commands) or any(row.error for row in response) or world.get_snapshot().frame != before:
                raise RuntimeError('marker batch failed or advanced the world')
            tick = world.tick()
            snapshot = world.get_snapshot()
            if tick != before + 1 or snapshot.frame != tick:
                raise RuntimeError('unexpected marker tick')
            parent_pose = anchor.get_transform()
            if (parent_pose.location.distance(parent.location) > .01 or
                    angular_difference_degrees(parent_pose.rotation.yaw, parent.rotation.yaw) > .01):
                raise RuntimeError('camera parent differs from command')
            for name in NAMES:
                marker_pose = markers[name].get_transform()
                if marker_pose.location.distance(requested[name].location) > .01:
                    raise RuntimeError('marker differs from command: ' + name)
            observed = {name: pose(sensor.get_transform()) for name, sensor in cameras.sensors.items()}
            cameras.observe(snapshot, 'continuation')
            timeline.append({'frame': tick, 'bit': bit, 'elapsed_seconds': snapshot.timestamp.elapsed_seconds,
                             'parent_transform': pose(parent_pose), 'observed_camera_transforms': observed})
        manifest = cameras.finish()
        cameras = None
        (args.output_dir / 'timeline.json').write_text(json.dumps(timeline, indent=2, allow_nan=False) + '\n')
        images, analysis, metadata_errors = {}, {}, {}
        for name in NAMES:
            imgs = [cv2.resize(read_image(args.output_dir / 'cameras', frame['images'][name], (1600, 900)),
                               (480, 270), interpolation=cv2.INTER_AREA) for frame in manifest['frames']]
            images[name] = imgs
            analysis[name] = analyze(imgs, sequence, red_marker_only=True)
            time_delta, location_error, basis_error, sampled_pose_error = [], [], [], []
            for row, frame in zip(timeline, manifest['frames']):
                metadata = frame['images'][name]['measurement_metadata']
                observed = row['observed_camera_transforms'][name]
                time_delta.append(metadata['timestamp'] - row['elapsed_seconds'])
                expected = expected_sensor_location(row['parent_transform'], configs[name]['pose'])
                location_error.append(max(abs(a-b) for a,b in zip(metadata['location'], expected)))
                observed_axes, expected_axes = rotation_axes(metadata['rotation']), expected_sensor_axes(row['parent_transform'], configs[name]['pose'])
                basis_error.append(max(abs(a-b) for x,y in zip(observed_axes, expected_axes) for a,b in zip(x,y)))
                sampled_pose_error.append(max(abs(a-b) for key in ('location', 'rotation')
                                               for a,b in zip(metadata[key], observed[key])))
            metadata_errors[name] = {'timestamp_delta_min_s': min(time_delta), 'timestamp_delta_max_s': max(time_delta),
                'location_max_error_m': max(location_error), 'orientation_basis_max_error': max(basis_error),
                'sampled_pose_max_component_error': max(sampled_pose_error)}
        output_video = args.output_dir / 'six_camera_marker.mp4'
        video(output_video, images, sequence, analysis)
        report.update(ticks=len(timeline), camera_frames=len(manifest['frames']), cameras=list(NAMES),
                      camera_configurations=configs, actual_camera_attributes=actual_attributes, metadata_errors=metadata_errors,
                      marker_analysis=analysis, video=str(output_video))
    except Exception as exc:
        report['failure'] = {'type': type(exc).__name__, 'message': str(exc)}
        raise
    finally:
        try:
            if cameras is not None:
                cameras.close()
            for actor in list(markers.values()) + ([anchor] if anchor is not None else []):
                if actor is not None and actor.is_alive:
                    actor.destroy()
            client.get_world().apply_settings(original_settings)
        finally:
            (args.output_dir / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print(json.dumps({name: {k: analysis[name][k] for k in ('scored_frames', 'unambiguous_frames', 'same_frame_matches')}
                      for name in NAMES}, indent=2))
    print(json.dumps(metadata_errors, indent=2))


if __name__ == '__main__':
    main()
