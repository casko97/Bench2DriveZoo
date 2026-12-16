#!/usr/bin/env python3
"""Compare fixed-camera CARLA rendering across fresh, controlled world reloads.

This is not a benchmark event, policy replay, pose-validation or training test.
Run only against a dedicated server.
"""
import argparse
import hashlib
import json
from pathlib import Path
import queue

import carla
import cv2
import numpy as np

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--port', type=int, required=True)
parser.add_argument('--output', type=Path, required=True)
parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
parser.add_argument('--warmup', type=int, default=20)
parser.add_argument('--frames', type=int, default=10)
args = parser.parse_args()
if not 1 <= args.warmup <= 100 or not 1 <= args.frames <= 40:
    parser.error('warmup must be 1–100 and frames 1–40')
args.output.mkdir(parents=True, exist_ok=False)
client = carla.Client('127.0.0.1', args.port)
client.set_timeout(180)
world = client.get_world()
original = world.get_settings()
conditions = [('dry_postprocess', 0., True), ('rain_postprocess', 50., True),
              ('rain_no_postprocess', 50., False)]
records = {}
report = {'scope': 'fixed camera and static Town02 in fresh world reloads; not benchmark replay or training validation',
          'training_ready': False, 'warmup_ticks': args.warmup, 'sample_frames': args.frames,
          'conditions': {}, 'failure': None}
camera = None
try:
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = .05
    world.apply_settings(settings)
    world = client.load_world('Town02', reset_settings=False)
    for name, rain, postprocess in conditions:
        runs = []
        for repetition in range(2):
            world = client.reload_world(reset_settings=False)
            settings = world.get_settings()
            if not settings.synchronous_mode or abs(settings.fixed_delta_seconds - .05) > 1e-8:
                raise RuntimeError('synchronous fixed timestep was not preserved on reload')
            weather = carla.WeatherParameters(cloudiness=100., precipitation=rain,
                precipitation_deposits=100. if rain else 0., wetness=80. if rain else 0.,
                wind_intensity=80. if rain else 0., fog_density=10., sun_altitude_angle=45., sun_azimuth_angle=-1.)
            world.set_weather(weather)
            camera_bp = world.get_blueprint_library().find('sensor.camera.rgb')
            for key, value in {'image_size_x': '800', 'image_size_y': '450', 'fov': '70',
                               'enable_postprocess_effects': str(postprocess).lower()}.items():
                if not camera_bp.has_attribute(key):
                    raise RuntimeError('camera blueprint lacks {}'.format(key))
                camera_bp.set_attribute(key, value)
            pose = carla.Transform(carla.Location(x=40.76775, y=234.159, z=1.815), carla.Rotation(yaw=89.0194))
            response = client.apply_batch_sync([carla.command.SpawnActor(camera_bp, pose)], False)
            if len(response) != 1 or response[0].error:
                raise RuntimeError('camera spawn failed: {}'.format(response[0].error if response else 'no response'))
            camera = world.get_actor(response[0].actor_id)
            if camera is None:
                raise RuntimeError('camera is unavailable after spawn')
            images = queue.Queue()
            camera.listen(images.put)
            frame_records, arrays = [], []
            for offset in range(args.warmup + args.frames):
                frame = world.tick()
                while True:
                    image = images.get(timeout=60)
                    if image.frame == frame:
                        break
                    if image.frame > frame:
                        raise RuntimeError('camera skipped requested frame')
                if offset < args.warmup:
                    continue
                snapshot = world.get_snapshot()
                actor = snapshot.find(camera.id)
                if snapshot.frame != frame or actor is None:
                    raise RuntimeError('camera or world snapshot missing for frame')
                transform = actor.get_transform()
                pixels = np.frombuffer(image.raw_data, dtype=np.uint8).reshape((image.height, image.width, 4)).copy()
                path = args.output / '{}_{}_{}.png'.format(name, repetition, offset-args.warmup)
                ok, encoded = cv2.imencode('.png', pixels)
                if not ok:
                    raise RuntimeError('PNG encoding failed')
                data = encoded.tobytes()
                path.write_bytes(data)
                lights = sorted((round(light.get_location().x, 2), round(light.get_location().y, 2),
                                 str(light.get_state()), light.is_frozen())
                                for light in world.get_actors().filter('traffic.traffic_light'))
                frame_records.append({'frame': frame, 'elapsed_seconds': snapshot.timestamp.elapsed_seconds,
                    'pose': {'location': [transform.location.x, transform.location.y, transform.location.z],
                             'rotation': [transform.rotation.pitch, transform.rotation.yaw, transform.rotation.roll]},
                    'lights': lights, 'file': path.name, 'png_sha256': hashlib.sha256(data).hexdigest(),
                    'raw_sha256': hashlib.sha256(pixels.tobytes()).hexdigest()})
                arrays.append(pixels)
            camera.stop()
            response = client.apply_batch_sync([carla.command.DestroyActor(camera.id)], False)
            if len(response) != 1 or response[0].error:
                raise RuntimeError('camera destruction failed')
            camera = None
            runs.append({'episode_id': world.id, 'frames': frame_records})
            records[(name, repetition)] = arrays
        measurements = []
        for left, right in zip(records[(name, 0)], records[(name, 1)]):
            delta = np.abs(left[:, :, :3].astype(np.int16) - right[:, :, :3].astype(np.int16))
            measurements.append({'mean_absolute_bgr': float(delta.mean()),
                                 'fraction_pixels_differing': float(np.any(delta != 0, axis=2).mean()),
                                 'exact_match': bool(np.array_equal(left, right))})
        report['conditions'][name] = {'precipitation': rain, 'postprocess': postprocess, 'runs': runs,
            'pair_measurements': measurements,
            'pose_matches': all(a['pose'] == b['pose'] for a, b in zip(runs[0]['frames'], runs[1]['frames'])),
            'light_states_match': all(a['lights'] == b['lights'] for a, b in zip(runs[0]['frames'], runs[1]['frames']))}
except Exception as exc:
    report['failure'] = '{}: {}'.format(type(exc).__name__, exc)
    raise
finally:
    if camera is not None:
        try:
            camera.stop(); camera.destroy()
        except RuntimeError:
            pass
    try:
        client.get_world().apply_settings(original)
    finally:
        (args.output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
print(json.dumps({'output': str(args.output), 'conditions': list(report['conditions']), 'training_ready': False}))
