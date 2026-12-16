#!/usr/bin/env python3
"""Compare staggered same-seed GNSS sensors on a dedicated CARLA server."""
import argparse
import json
import queue
import time

import carla

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--port', type=int, required=True)
parser.add_argument('--output', required=True)
parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
args = parser.parse_args()
client = carla.Client('127.0.0.1', args.port)
client.set_timeout(90)
world = client.get_world()
settings = world.get_settings()
settings.synchronous_mode = True
settings.fixed_delta_seconds = .05
world.apply_settings(settings)
blueprint = world.get_blueprint_library().find('sensor.other.gnss')
for key, value in {'noise_seed': 0, 'noise_lat_stddev': 0.000005,
                   'noise_lon_stddev': 0.000005, 'noise_alt_stddev': 0.000005,
                   'sensor_tick': .01}.items():
    blueprint.set_attribute(key, str(value))
transform = carla.Transform(carla.Location(x=10, y=20, z=2))
sensors = []
try:
    first = world.spawn_actor(blueprint, transform)
    sensors.append(first)
    q1 = queue.Queue()
    first.listen(q1.put)
    time.sleep(.5)
    first_data, second_data = [], []
    for _ in range(30):
        frame = world.tick()
        reading = q1.get(timeout=10)
        if reading.frame != frame:
            raise RuntimeError('first sensor frame mismatch')
        first_data.append([reading.latitude, reading.longitude, reading.altitude])
    second = world.spawn_actor(blueprint, transform)
    sensors.append(second)
    q2 = queue.Queue()
    second.listen(q2.put)
    time.sleep(.5)
    for _ in range(50):
        frame = world.tick()
        a, b = q1.get(timeout=10), q2.get(timeout=10)
        if a.frame != frame or b.frame != frame:
            raise RuntimeError('sensor frame mismatch')
        first_data.append([a.latitude, a.longitude, a.altitude])
        second_data.append([b.latitude, b.longitude, b.altitude])
    age_matches = [i for i in range(len(first_data)-len(second_data)+1)
                   if first_data[i:i+len(second_data)] == second_data]
    same_frame_matches = sum(a == b for a, b in zip(first_data[30:], second_data))
    result = {'status': 'complete', 'first_sensor_samples': len(first_data),
              'second_sensor_samples': len(second_data), 'stagger_ticks': 30,
              'noise_seed': 0, 'same_frame_matches': same_frame_matches,
              'identical_sequence_start_indices': age_matches,
              'first_sensor_first_three': first_data[:3], 'second_sensor_first_three': second_data[:3],
              'limitation': 'fixed transform and controlled sensor lifetimes; does not determine event noise age'}
    with open(args.output, 'x') as out:
        json.dump(result, out, indent=2)
        out.write('\n')
    print(json.dumps(result), flush=True)
finally:
    for sensor in sensors:
        sensor.stop()
        sensor.destroy()
    settings.synchronous_mode = False
    settings.fixed_delta_seconds = None
    world.apply_settings(settings)
