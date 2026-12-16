#!/usr/bin/env python3
"""Compare fixed CARLA LiDAR across fresh dry/rain world reloads."""
import argparse
import hashlib
import json
from pathlib import Path
import queue
import sys
import carla
import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.lidar_capture import collector_lidar_attributes, encode_lidar_points

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('--port', type=int, required=True)
p.add_argument('--output', type=Path, required=True)
p.add_argument('--confirm-dedicated-server', action='store_true', required=True)
p.add_argument('--warmup', type=int, default=20)
p.add_argument('--frames', type=int, default=10)
args = p.parse_args()
if not 1 <= args.warmup <= 100 or not 1 <= args.frames <= 40:
    p.error('invalid frame counts')
args.output.mkdir(parents=True, exist_ok=False)
client = carla.Client('127.0.0.1', args.port)
client.set_timeout(180)
report = {'scope': 'fixed actor-free Town02 LiDAR across fresh reloads; no benchmark validation',
          'training_ready': False, 'warmup_ticks': args.warmup, 'sample_frames': args.frames,
          'conditions': {}, 'failure': None}
sensor = None
original = None
try:
    world = client.get_world()
    original = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = .05
    world.apply_settings(settings)
    world = client.load_world('Town02', reset_settings=False)
    for label, rain in (('dry', 0.), ('rain', 50.)):
        runs, arrays = [], []
        for repeat in range(2):
            world = client.reload_world(reset_settings=False)
            settings = world.get_settings()
            if not settings.synchronous_mode or abs(settings.fixed_delta_seconds-.05) > 1e-8:
                raise RuntimeError('reload did not preserve fixed synchronous settings')
            world.set_weather(carla.WeatherParameters(cloudiness=100., precipitation=rain,
                precipitation_deposits=100. if rain else 0., wetness=80. if rain else 0.,
                wind_intensity=80. if rain else 0., fog_density=10., sun_altitude_angle=45.))
            bp = world.get_blueprint_library().find('sensor.lidar.ray_cast')
            attrs = collector_lidar_attributes({})
            attrs['noise_seed'] = '0'
            for key, value in attrs.items():
                if not bp.has_attribute(key):
                    raise ValueError('LiDAR blueprint lacks {}'.format(key))
                bp.set_attribute(key, value)
            pose = carla.Transform(carla.Location(x=43.4036, y=239.2045, z=2.055), carla.Rotation(yaw=90.))
            response = client.apply_batch_sync([carla.command.SpawnActor(bp, pose)], False)
            if len(response) != 1 or response[0].error:
                raise RuntimeError('LiDAR spawn failed')
            sensor = world.get_actor(response[0].actor_id)
            if sensor is None:
                raise RuntimeError('spawned LiDAR is unavailable')
            q = queue.Queue()
            sensor.listen(q.put)
            samples, images = [], []
            for tick in range(args.warmup + args.frames):
                frame = world.tick()
                while True:
                    sweep = q.get(timeout=60)
                    if sweep.frame == frame:
                        break
                    if sweep.frame > frame:
                        raise RuntimeError('LiDAR frame skipped')
                if tick < args.warmup:
                    continue
                snapshot = world.get_snapshot()
                actor = snapshot.find(sensor.id)
                if snapshot.frame != frame or actor is None:
                    raise RuntimeError('LiDAR snapshot unavailable')
                transform = actor.get_transform()
                points = np.frombuffer(sweep.raw_data, dtype=np.float32).reshape((-1, 4)).copy()
                data = encode_lidar_points(points)
                path = args.output / '{}_{}_{}.npy'.format(label, repeat, tick - args.warmup)
                path.write_bytes(data)
                samples.append({'frame': frame, 'points': len(points), 'file': path.name,
                    'raw_sha256': hashlib.sha256(points.tobytes()).hexdigest(),
                    'npy_sha256': hashlib.sha256(data).hexdigest(), 'horizontal_angle': float(sweep.horizontal_angle),
                    'pose': {'location': [transform.location.x, transform.location.y, transform.location.z],
                             'rotation': [transform.rotation.pitch, transform.rotation.yaw, transform.rotation.roll]}})
                images.append(points)
            sensor.stop()
            response = client.apply_batch_sync([carla.command.DestroyActor(sensor.id)], False)
            if len(response) != 1 or response[0].error:
                raise RuntimeError('LiDAR destruction failed')
            sensor = None
            runs.append(samples)
            arrays.append(images)
        comparisons = []
        for a, b in zip(arrays[0], arrays[1]):
            if not len(a) or not len(b):
                raise RuntimeError('empty LiDAR sweep')
            dist = cKDTree(b[:, :3]).query(a[:, :3], k=1)[0]
            comparisons.append({'exact_match': a.tobytes() == b.tobytes(),
                                'fraction_within_1cm': float(np.mean(dist <= .01)),
                                'fraction_over_10cm': float(np.mean(dist > .1)),
                                'p95_distance_m': float(np.quantile(dist, .95))})
        report['conditions'][label] = {'precipitation': rain, 'runs': runs, 'comparisons': comparisons,
            'pose_matches': all(a['pose'] == b['pose'] for a, b in zip(*runs)),
            'horizontal_angle_matches': all(a['horizontal_angle'] == b['horizontal_angle'] for a, b in zip(*runs))}
except Exception as exc:
    report['failure'] = '{}: {}'.format(type(exc).__name__, exc)
    raise
finally:
    if sensor is not None:
        try:
            sensor.stop(); sensor.destroy()
        except RuntimeError:
            pass
    try:
        if original is not None:
            client.get_world().apply_settings(original)
    finally:
        (args.output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
print(json.dumps({'output': str(args.output), 'conditions': list(report['conditions']), 'training_ready': False}))
