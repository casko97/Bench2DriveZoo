#!/usr/bin/env python3
"""Experimental PDM start from a laterally displaced moving ego in Town01.

Dedicated server only. This is a synthetic probe and creates no feedback data.
"""
import argparse
import json
import math
import os
from pathlib import Path
import queue
import random
import subprocess
import sys
import time

from probe_pdm_checkpoint_takeover import (AutoPilot, CarlaDataProvider, EXPECTED_REVISION, GARAGE,
    PdmLiteAdapter, carla, control_dict, np, reactive, route_for_ego)
from privileged_route_planner import PrivilegedRoutePlanner
from feedback_pipeline.benchmark_route_geometry import inspect_route_geometry


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--tm-port', type=int, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--mode', choices=('garage', 'force_normal'), required=True)
    parser.add_argument('--offset-m', type=float, default=2.2)
    parser.add_argument('--ticks', type=int, default=60)
    args = parser.parse_args()
    if not math.isfinite(args.offset_m) or not 2.05 <= args.offset_m <= 3.0 or not 1 <= args.ticks <= 100:
        parser.error('offset must be 2.05–3 m and ticks must be 1–100')
    revision = subprocess.check_output(['git', '-C', str(GARAGE), 'rev-parse', 'HEAD'], text=True).strip()
    if revision != EXPECTED_REVISION or subprocess.check_output(
            ['git', '-C', str(GARAGE), 'status', '--porcelain', '--untracked-files=no'], text=True).strip():
        raise RuntimeError('Garage revision or tracked files differ from validated expert')
    args.output.mkdir(parents=True, exist_ok=False)
    os.chdir(str(GARAGE))
    os.environ['DATAGEN'], os.environ['DEBUG_CHALLENGE'] = '0', '0'
    os.environ.pop('SAVE_PATH', None)
    random.seed(0); np.random.seed(0)
    client = carla.Client('127.0.0.1', args.port); client.set_timeout(180)
    original_settings = client.get_world().get_settings()
    actors, tm, sensors, adapter = {}, None, [], None
    old_hero, old_setup = CarlaDataProvider.get_hero_actor, PrivilegedRoutePlanner.setup_route
    planner_calls, rows, collisions = [], [], []
    result = {'scope': 'synthetic off-center controlled probe; not a benchmark event or accepted rollout',
              'mode': args.mode, 'offset_m': args.offset_m, 'training_ready': False, 'failure': None}
    try:
        world, _, _, actors, tm = reactive.setup(client, 'Town01', args.tm_port, 17)
        ego = actors['expert']
        CarlaDataProvider.set_client(client); CarlaDataProvider.set_world(world)
        gps, route = route_for_ego(world, ego)
        route_rows = [{'location': {'x': t.location.x, 'y': t.location.y, 'z': t.location.z},
                       'road_option': int(option.value)} for t, option in route]
        result['route'] = route_rows
        transform = ego.get_transform()
        yaw = math.radians(route[0][0].rotation.yaw)
        transform.rotation.yaw = route[0][0].rotation.yaw
        transform.location.x = route[0][0].location.x - args.offset_m * math.sin(yaw)
        transform.location.y = route[0][0].location.y + args.offset_m * math.cos(yaw)
        ego.set_transform(transform)
        ego.set_target_velocity(carla.Vector3D(x=3.0 * math.cos(yaw), y=3.0 * math.sin(yaw), z=0.0))
        blueprint = world.get_blueprint_library().find('sensor.other.imu')
        imu = world.spawn_actor(blueprint, carla.Transform(), attach_to=ego)
        sensors.append(imu); imu_queue = queue.Queue(); imu.listen(imu_queue.put)
        camera_bp = world.get_blueprint_library().find('sensor.camera.rgb')
        camera_bp.set_attribute('image_size_x', '640'); camera_bp.set_attribute('image_size_y', '360')
        camera = world.spawn_actor(camera_bp, carla.Transform(carla.Location(x=1.5, z=2.4)), attach_to=ego)
        sensors.append(camera); camera_queue = queue.Queue(); camera.listen(camera_queue.put)
        collision_sensor = world.spawn_actor(world.get_blueprint_library().find('sensor.other.collision'),
                                             carla.Transform(), attach_to=ego)
        sensors.append(collision_sensor)
        def on_collision(event):
            impulse = event.normal_impulse
            collisions.append({'frame': event.frame, 'other_actor_id': event.other_actor.id,
                               'other_actor_type': event.other_actor.type_id,
                               'normal_impulse': [impulse.x, impulse.y, impulse.z]})
        collision_sensor.listen(on_collision)
        world.tick()
        def for_frame(q, frame):
            while True:
                value = q.get(timeout=60)
                if value.frame == frame:
                    return value
                if value.frame > frame:
                    raise RuntimeError('sensor skipped frame {}'.format(frame))
        frame = world.get_snapshot().frame
        data, image = for_frame(imu_queue, frame), for_frame(camera_queue, frame)
        for actor in actors.values():
            CarlaDataProvider.register_actor(actor)
        CarlaDataProvider.on_carla_tick()
        CarlaDataProvider.get_hero_actor = staticmethod(lambda: ego)
        distance = route[0][0].location.distance(ego.get_location())
        result['route_start_distance_m'] = distance
        if distance <= 2:
            raise RuntimeError('ego did not start beyond the PDM parking-exit threshold')
        def observed_setup(planner, plan, w, m, parking_exit, vehicle_loc):
            chosen = False if args.mode == 'force_normal' else parking_exit
            planner_calls.append({'inferred_parking_exit': bool(parking_exit), 'used_parking_exit': bool(chosen)})
            return old_setup(planner, plan, w, m, chosen, vehicle_loc)
        PrivilegedRoutePlanner.setup_route = observed_setup
        adapter = PdmLiteAdapter(AutoPilot, CarlaDataProvider, config_path='', route_index=0,
            world=world, ego=ego, gps_route=gps, world_route=route, scenario_state=[],
            provenance={'revision': revision, 'experimental_start_mode': args.mode}, traffic_manager=tm)
        import cv2
        writer = cv2.VideoWriter(str(args.output / 'front.mp4'), cv2.VideoWriter_fourcc(*'mp4v'), 20, (640, 360))
        if not writer.isOpened():
            raise RuntimeError('video writer failed')
        try:
            for index in range(args.ticks):
                snapshot = world.get_snapshot()
                values = [data.accelerometer.x, data.accelerometer.y, data.accelerometer.z,
                          data.gyroscope.x, data.gyroscope.y, data.gyroscope.z, data.compass]
                control = adapter.run_step({'imu': (snapshot.frame, np.asarray(values))}, snapshot.timestamp.elapsed_seconds)
                if world.get_snapshot().frame != snapshot.frame:
                    raise RuntimeError('world advanced during inference')
                pos, vel, rotation = ego.get_location(), ego.get_velocity(), ego.get_transform().rotation
                geometry = inspect_route_geometry(route_rows, [pos.x, pos.y, pos.z], rotation.yaw)
                rows.append({'frame': snapshot.frame, 'location': [pos.x, pos.y, pos.z],
                             'yaw_degrees': rotation.yaw, 'speed_mps': vel.length(),
                             'route_geometry': geometry, 'control': control_dict(control)})
                pixels = np.frombuffer(image.raw_data, dtype=np.uint8).reshape((image.height, image.width, 4))
                writer.write(pixels[:, :, :3])
                ego.apply_control(control); world.tick()
                frame = world.get_snapshot().frame
                data, image = for_frame(imu_queue, frame), for_frame(camera_queue, frame)
                CarlaDataProvider.on_carla_tick()
        finally:
            writer.release()
        if len(planner_calls) != 1 or not planner_calls[0]['inferred_parking_exit']:
            raise RuntimeError('expected one inferred parking-exit planner initialization')
        # Collision callbacks are asynchronous. Allow a short drain without
        # ticking and preserve this limitation instead of claiming completeness.
        time.sleep(0.5)
        collision_sensor.stop()
        result.update(planner_calls=planner_calls, frames=rows, observed_collisions=list(collisions),
                      collision_scope='callbacks observed through the final tick and a 0.5 s drain; not proof of no contact')
    except Exception as exc:
        result['failure'] = '{}: {}'.format(type(exc).__name__, exc)
        raise
    finally:
        PrivilegedRoutePlanner.setup_route = old_setup
        if adapter is not None:
            adapter.close()
        CarlaDataProvider.get_hero_actor = old_hero
        for sensor in sensors:
            if sensor.is_listening:
                sensor.stop()
            sensor.destroy()
        if tm is not None:
            reactive.close(tm, actors, args.tm_port)
        client.get_world().apply_settings(original_settings)
        (args.output / 'report.json').write_text(json.dumps(result, indent=2, allow_nan=False) + '\n')


if __name__ == '__main__':
    main()
