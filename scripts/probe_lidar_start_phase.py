#!/usr/bin/env python3
"""Compare two otherwise identical LiDARs started one tick apart on a disposable server."""
import argparse
import json
from pathlib import Path
import queue
import sys

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla
from feedback_pipeline.lidar_capture import collector_lidar_spec, collector_lidar_attributes


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port', type=int, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--confirm-dedicated-server', required=True, action='store_true')
    args = p.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(60)
    world = client.get_world()
    settings = world.get_settings()
    settings.synchronous_mode, settings.fixed_delta_seconds = True, .05
    world.apply_settings(settings)
    sensors, ego = [], None
    try:
        bp = world.get_blueprint_library().find('vehicle.lincoln.mkz_2020')
        ego = world.try_spawn_actor(bp, world.get_map().get_spawn_points()[0])
        if ego is None:
            raise RuntimeError('ego spawn failed')
        ego.set_simulate_physics(False)
        spec = collector_lidar_spec()
        def spawn():
            lidar = world.get_blueprint_library().find(spec['type'])
            for key, value in collector_lidar_attributes({}).items():
                lidar.set_attribute(key, str(value))
            lidar.set_attribute('sensor_tick', '0.05')
            lidar.set_attribute('noise_seed', '0')
            sensor = world.spawn_actor(lidar, carla.Transform(carla.Location(x=spec['x'], y=spec['y'], z=spec['z'])), attach_to=ego)
            q = queue.Queue()
            sensor.listen(q.put_nowait)
            sensors.append(sensor)
            return q
        early = spawn()
        first_frame = world.tick()
        first = early.get(timeout=20)
        if first.frame != first_frame:
            raise ValueError('first sensor frame mismatch')
        late = spawn()
        advanced = [world.tick() for _ in range(8)]
        def drain(q):
            data = {}
            while True:
                try:
                    item = q.get(timeout=2)
                except queue.Empty:
                    break
                if item.frame in data:
                    raise ValueError('duplicate sensor frame')
                data[item.frame] = item
            return data
        early_rows, late_rows = drain(early), drain(late)
        shared = sorted(set(early_rows) & set(late_rows) & set(advanced))
        if len(shared) < 3:
            raise ValueError('too few shared post-start sensor frames')
        rows = []
        for frame in shared:
            a, b = early_rows[frame], late_rows[frame]
            row = {'frame': frame, 'early_horizontal_angle': float(a.horizontal_angle),
                   'late_horizontal_angle': float(b.horizontal_angle)}
            for label, item in (('early', a), ('late', b)):
                points = np.frombuffer(item.raw_data, dtype=np.float32).reshape(-1, 4)
                angles = np.degrees(np.arctan2(points[:, 1], points[:, 0]))
                row[label + '_azimuth_bins'] = np.histogram(angles, bins=np.linspace(-180., 180., 13))[0].tolist()
            rows.append(row)
        result = {'scope': 'two stationary LiDARs spawned one tick apart; not a benchmark reconstruction',
                  'first_frame': first_frame, 'first_horizontal_angle': float(first.horizontal_angle),
                  'advanced_frames': advanced, 'early_frames': sorted(early_rows), 'late_frames': sorted(late_rows),
                  'rows': rows, 'training_ready': False}
        with args.output.open('x') as out:
            json.dump(result, out, indent=2, allow_nan=False)
            out.write('\n')
        print(json.dumps({'samples': len(rows), 'first_comparison': rows[0]}))
    finally:
        for sensor in sensors:
            sensor.stop()
            sensor.destroy()
        if ego is not None:
            ego.destroy()


if __name__ == '__main__':
    main()
