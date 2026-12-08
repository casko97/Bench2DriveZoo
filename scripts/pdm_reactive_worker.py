#!/usr/bin/env python3
"""Serve PDM controls for a controlled synchronous world over a private socket."""
import argparse
import json
import math
import os
from pathlib import Path
import random
import subprocess
import sys
import time
import traceback

ROOT = Path(__file__).resolve().parents[1]
GARAGE = Path(os.environ.get('CARLA_GARAGE_ROOT', '/home/casko/phd-code/Bench2DriveZoo-pdm-light/downloads/carla_garage'))
CARLA_ROOT = Path(os.environ.get('CARLA_CHECKPOINT_ROOT', '/home/casko/phd-code/carla-casko/deterministic-cpt'))
sys.path[:0] = [str(ROOT), str(GARAGE / 'team_code'), str(GARAGE / 'leaderboard_autopilot'),
                str(GARAGE / 'scenario_runner_autopilot'), str(CARLA_ROOT / 'PythonAPI/carla')]


def send(stream, value):
    stream.write((json.dumps(value, allow_nan=False) + '\n').encode())
    stream.flush()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--fd', type=int, required=True)
    p.add_argument('--port', type=int, required=True)
    p.add_argument('--tm-port', type=int, required=True)
    args = p.parse_args()
    stream = os.fdopen(args.fd, 'r+b', buffering=0)
    adapter = None
    try:
        from probe_pdm_checkpoint_takeover import (EXPECTED_REVISION, AutoPilot, CarlaDataProvider,
                                                   PdmLiteAdapter, carla, np, control_dict, file_digest)
        from agents.navigation.local_planner import RoadOption
        from feedback_pipeline.controlled_route import deserialize_dense_route
        from feedback_pipeline.pdm_route_alignment import align_controlled_route
        revision = subprocess.check_output(['git', '-C', str(GARAGE), 'rev-parse', 'HEAD'], text=True).strip()
        if revision != EXPECTED_REVISION or subprocess.check_output(
                ['git', '-C', str(GARAGE), 'status', '--porcelain', '--untracked-files=no'], text=True).strip():
            raise RuntimeError('Garage revision or tracked files differ from the validated expert')
        os.chdir(str(GARAGE))
        os.environ['DATAGEN'] = '0'
        os.environ['DEBUG_CHALLENGE'] = '0'
        os.environ.pop('SAVE_PATH', None)
        random.seed(0)
        np.random.seed(0)
        client = carla.Client('127.0.0.1', args.port)
        client.set_timeout(180)
        world = client.get_world()
        send(stream, {'status': 'connected', 'episode_id': world.id})
        initial = json.loads(stream.readline())
        if initial == {'stop': True}:
            return
        if initial.get('initialize') is not True:
            raise ValueError('expected a PDM initialization request')
        frame, ego_id, ids = initial['frame'], initial['ego_id'], initial['actor_ids']
        route_path = Path(initial['route'])
        # A newly connected client may first see an older streamed snapshot;
        # let the initial episode update arrive without ticking the world.
        deadline = time.monotonic() + 10
        while world.get_snapshot().frame < frame and time.monotonic() < deadline:
            time.sleep(.05)
        actual_frame = world.get_snapshot().frame
        synchronous = world.get_settings().synchronous_mode
        if actual_frame != frame or not synchronous:
            raise RuntimeError('worker connected at frame {}, expected {}; synchronous={}'.format(
                actual_frame, frame, synchronous))
        if (type(frame) is not int or type(ego_id) is not int or not isinstance(ids, list) or
                any(type(value) is not int for value in ids) or len(set(ids)) != len(ids) or ego_id not in ids):
            raise ValueError('invalid controlled actor IDs')
        actors = [world.get_actor(value) for value in ids]
        if any(actor is None or not actor.is_alive for actor in actors):
            raise RuntimeError('controlled actor is unavailable')
        ego = next(actor for actor in actors if actor.id == ego_id)
        CarlaDataProvider.set_client(client)
        CarlaDataProvider.set_world(world)
        for actor in actors:
            CarlaDataProvider.register_actor(actor)
            CarlaDataProvider._carla_actor_pool[actor.id] = actor
        CarlaDataProvider.on_carla_tick()
        CarlaDataProvider.get_hero_actor = staticmethod(lambda: ego)
        def transform(location, rotation):
            return carla.Transform(carla.Location(**location), carla.Rotation(**rotation))
        gps, route = deserialize_dense_route(json.loads(route_path.read_text()), transform, RoadOption)
        align_route = initial.get('align_route', False)
        if type(align_route) is not bool:
            raise ValueError('invalid controlled route alignment flag')
        route_alignment = None
        if align_route:
            gps, route, route_alignment = align_controlled_route(gps, route, ego.get_transform())
        elif ego.get_location().distance(route[0][0].location) > 5.0:
            raise RuntimeError('saved synthetic route starts too far from the reconstructed ego')
        provenance = {'revision': revision, 'autopilot_sha256': file_digest(GARAGE / 'team_code/autopilot.py'),
                      'config_sha256': file_digest(GARAGE / 'team_code/config.py'),
                      'route_sha256': file_digest(route_path),
                      'speed_limits_sha256': file_digest(GARAGE / 'team_code/speed_limits' /
                          (world.get_map().name.rsplit('/', 1)[-1] + '_speed_limits.npy')),
                      'scenario_state': []}
        if route_alignment is not None:
            provenance['route_alignment'] = route_alignment
        adapter = PdmLiteAdapter(AutoPilot, CarlaDataProvider, config_path='', route_index=0,
            world=world, ego=ego, gps_route=gps, world_route=route, scenario_state=[], provenance=provenance)
        if world.get_snapshot().frame != frame:
            raise RuntimeError('world advanced during PDM initialization')
        send(stream, {'status': 'ready', 'frame': frame, 'provenance': adapter.provenance})
        previous_frame = frame - 1
        for line in stream:
            request = json.loads(line)
            if request == {'stop': True}:
                break
            frame, timestamp, imu = request['frame'], request['timestamp'], request['imu']
            if (type(frame) is not int or frame != previous_frame + 1 or
                    type(timestamp) not in (int, float) or not math.isfinite(timestamp) or
                    not isinstance(imu, list) or len(imu) != 7 or
                    any(type(value) not in (int, float) or not math.isfinite(value) for value in imu)):
                raise ValueError('invalid or out-of-sequence PDM observation')
            snapshot = world.get_snapshot()
            if snapshot.frame != frame or abs(snapshot.timestamp.elapsed_seconds - timestamp) > 1e-4:
                raise RuntimeError('PDM observation is not the current simulator frame')
            CarlaDataProvider.on_carla_tick()
            control = adapter.run_step({'imu': (frame, np.asarray(imu, dtype=np.float64))}, timestamp)
            if world.get_snapshot().frame != frame:
                raise RuntimeError('world advanced during PDM inference')
            send(stream, {'status': 'control', 'frame': frame, 'control': control_dict(control)})
            previous_frame = frame
    except Exception as exc:
        traceback.print_exc()
        try:
            send(stream, {'status': 'error', 'message': '{}: {}'.format(type(exc).__name__, exc)})
        except Exception:
            pass
        raise
    finally:
        if adapter is not None:
            adapter.close()
        stream.close()


if __name__ == '__main__':
    main()
