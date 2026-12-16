#!/usr/bin/env python3
"""Measure camera frame, timestamp and pose alignment on a dedicated CARLA server."""
import argparse
import json
import math
from pathlib import Path
import queue
import sys
import time

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla
from feedback_pipeline.openloop_camera_calibration import carla_transform_matrix


def matrix(pose):
    location, rotation = pose.location, pose.rotation
    return carla_transform_matrix({'x': location.x, 'y': location.y, 'z': location.z},
                                  {'pitch': rotation.pitch, 'yaw': rotation.yaw, 'roll': rotation.roll})


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port', type=int, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    args = p.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(180)
    world = client.get_world()
    settings = world.get_settings()
    settings.synchronous_mode, settings.fixed_delta_seconds = True, .05
    world.apply_settings(settings)
    world = client.load_world('Town02', reset_settings=False)
    actors, readings, snapshots = [], queue.Queue(), {}
    mounts = {'front': (0.8, 0., 0.), 'front_left': (.27, -.55, -55.),
              'front_right': (.27, .55, 55.), 'back': (-2., 0., 180.),
              'back_left': (-.32, -.55, -110.), 'back_right': (-.32, .55, 110.)}
    try:
        bp = world.get_blueprint_library().find('vehicle.lincoln.mkz_2020')
        ego = world.try_spawn_actor(bp, world.get_map().get_spawn_points()[0])
        if ego is None:
            raise RuntimeError('ego spawn failed')
        actors.append(ego)
        for name, (x, y, yaw) in mounts.items():
            bp = world.get_blueprint_library().find('sensor.camera.rgb')
            for key, value in (('image_size_x', '800'), ('image_size_y', '450'), ('fov', '70')):
                bp.set_attribute(key, value)
            sensor = world.spawn_actor(bp, carla.Transform(carla.Location(x=x, y=y, z=1.6),
                                       carla.Rotation(yaw=yaw)), attach_to=ego)
            actors.append(sensor)
            sensor.listen(lambda image, name=name: readings.put((name, image.frame, image.timestamp, matrix(image.transform))))
        for i in range(75):
            ego.apply_control(carla.VehicleControl(throttle=.55, steer=.4 if i >= 10 else 0.))
            world.tick()
            snapshot = world.get_snapshot()
            state = snapshot.find(ego.id)
            if state is None:
                raise RuntimeError('ego missing from snapshot')
            snapshots[snapshot.frame] = (snapshot.timestamp.elapsed_seconds, matrix(state.get_transform()))
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline and readings.qsize() < 6 * 70:
            time.sleep(.05)
        rows = []
        while not readings.empty():
            name, frame, timestamp, observed = readings.get_nowait()
            if frame not in snapshots:
                continue
            reference_time, ego_pose = snapshots[frame]
            x, y, yaw = mounts[name]
            mount = matrix(carla.Transform(carla.Location(x=x, y=y, z=1.6), carla.Rotation(yaw=yaw)))
            expected = ego_pose @ mount
            cosine = np.clip((np.trace(observed[:3, :3].T @ expected[:3, :3])-1)/2, -1., 1.)
            rows.append({'camera': name, 'frame': frame, 'timestamp_error_seconds': timestamp-reference_time,
                         'position_error_m': float(np.linalg.norm(observed[:3, 3]-expected[:3, 3])),
                         'rotation_error_deg': math.degrees(math.acos(cosine))})
        counts = {name: sum(r['camera'] == name for r in rows) for name in mounts}
        if min(counts.values()) < 50:
            raise RuntimeError('incomplete camera samples: {}'.format(counts))
        result = {'scope': 'moving camera metadata alignment; diagnostic only', 'training_ready': False,
                  'samples': rows, 'counts': counts,
                  'maximum_timestamp_error_seconds': max(abs(r['timestamp_error_seconds']) for r in rows),
                  'maximum_position_error_m': max(r['position_error_m'] for r in rows),
                  'maximum_rotation_error_deg': max(r['rotation_error_deg'] for r in rows),
                  'limitations': ['camera metadata agreement does not independently prove pixel exposure timing',
                                  'one synthetic scene is not a full scenario reconstruction']}
        with args.output.open('x') as out:
            json.dump(result, out, indent=2, allow_nan=False)
            out.write('\n')
        print(json.dumps({k: v for k, v in result.items() if k != 'samples'}))
    finally:
        for actor in reversed(actors):
            if actor.type_id.startswith('sensor.'):
                actor.stop()
            actor.destroy()


if __name__ == '__main__':
    main()
