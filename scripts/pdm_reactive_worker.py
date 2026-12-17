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


class TakeoverRefused(ValueError):
    def __init__(self, code, detail):
        super().__init__(detail)
        self.code = code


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
        from feedback_pipeline.pdm_route_alignment import align_controlled_route, assess_controlled_route, diagnostic_reanchor_index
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
        from feedback_pipeline.pdm_scenario_context import decode_active_scenarios
        scenario_entries = initial.get('active_scenarios', [])
        gps, route = deserialize_dense_route(json.loads(route_path.read_text()), transform, RoadOption)
        align_route = initial.get('align_route', False)
        diagnostic = initial.get('diagnostic_benchmark', False)
        reanchor = initial.get('diagnostic_reanchor', False)
        if (type(align_route) is not bool or type(diagnostic) is not bool or type(reanchor) is not bool or
                (diagnostic and not align_route) or (reanchor and not diagnostic)):
            raise ValueError('invalid controlled route alignment flag')
        route_alignment = None
        if diagnostic:
            route_alignment = assess_controlled_route(gps, route, ego.get_transform())
            if (route_alignment['aligned_start_distance_m'] >= 3.0 or
                    route_alignment['heading_error_degrees'] > 45.0 or route_alignment['used_waypoints'] < 2):  # PDM-Lite adds 50 m after the route end.
                code = ('off_route' if route_alignment['aligned_start_distance_m'] >= 3.0 else
                        'wrong_direction' if route_alignment['heading_error_degrees'] > 45.0 else 'at_route_end')
                raise TakeoverRefused(code, 'the car is {:.1f} m from the route, {:.0f} degrees off its direction, with {} '
                                      'route points left'.format(route_alignment['aligned_start_distance_m'],
                                      route_alignment['heading_error_degrees'], route_alignment['used_waypoints']))
            if reanchor:
                from feedback_pipeline.benchmark_route_geometry import inspect_route_geometry
                from feedback_pipeline.controlled_route import serialize_dense_route
                pose = ego.get_transform()
                geometry = inspect_route_geometry(serialize_dense_route(gps, route),
                    [pose.location.x, pose.location.y, pose.location.z], pose.rotation.yaw)
                if geometry['ambiguous']:
                    raise TakeoverRefused('ambiguous_route', 'the route passes this place more than once')
            index = route_alignment['removed_waypoints']
            gps, route = gps[index:], route[index:]
            route_alignment['scope'] = 'experimental benchmark diagnostic; not accepted route or production takeover'
        elif align_route:
            gps, route, route_alignment = align_controlled_route(gps, route, ego.get_transform())
        elif ego.get_location().distance(route[0][0].location) > 5.0:
            raise RuntimeError('saved synthetic route starts too far from the reconstructed ego')
        provenance = {'revision': revision, 'autopilot_sha256': file_digest(GARAGE / 'team_code/autopilot.py'),
                      'config_sha256': file_digest(GARAGE / 'team_code/config.py'),
                      'route_sha256': file_digest(route_path),
                      'speed_limits_sha256': file_digest(GARAGE / 'team_code/speed_limits' /
                          (world.get_map().name.rsplit('/', 1)[-1] + '_speed_limits.npy')),
                      'scenario_state': scenario_entries}
        if diagnostic:
            provenance['diagnostic_benchmark'] = True
            provenance['training_ready'] = False
            provenance['diagnostic_reanchor'] = reanchor
        if route_alignment is not None:
            provenance['route_alignment'] = route_alignment
        adapter = PdmLiteAdapter(AutoPilot, CarlaDataProvider, config_path='', route_index=0,
            world=world, ego=ego, gps_route=gps, world_route=route,
            scenario_state=decode_active_scenarios(scenario_entries, world.get_actor), provenance=provenance)
        diagnostic_data = []
        if diagnostic:
            from feedback_pipeline.pdm_actor_observation import (VehicleInputObserver, WalkerForecastObserver,
                                                              single_walker_forecast)
            vehicle_input_observer = VehicleInputObserver(adapter.agent._manage_route_obstacle_scenarios)
            adapter.agent._manage_route_obstacle_scenarios = vehicle_input_observer
            walker_forecast_observer = WalkerForecastObserver(adapter.agent.forecast_walkers)
            adapter.agent.forecast_walkers = walker_forecast_observer
            from feedback_pipeline.carla_windows import plain
            original_save = adapter.agent.save
            def observed_save(*args, **kwargs):
                data = original_save(*args, **kwargs)
                names = ('speed', 'target_speed', 'speed_limit', 'target_point', 'aim_wp', 'route',
                         'vehicle_hazard', 'vehicle_affecting_id', 'light_hazard', 'walker_hazard',
                         'walker_affecting_id', 'walker_close', 'walker_close_id',
                         'speed_reduced_by_obj_type', 'speed_reduced_by_obj_id', 'speed_reduced_by_obj_distance',
                         'stop_sign_hazard', 'brake', 'control_brake', 'junction', 'angle')
                observation = plain({name: data[name] for name in names})
                # Set earlier in this step; path_clear is PDM's decision to pass a two-way obstacle.
                observation['obstacles'] = [
                    {'type': name, 'path_clear': bool(values[-1]) if len(values) > 3 else None}
                    for name, values in CarlaDataProvider.active_scenarios]
                planner = adapter.agent._waypoint_planner
                positions = np.asarray(planner.route_points)
                location = ego.get_location()
                deltas = np.linalg.norm(positions[:, :2] - np.array([location.x, location.y]), axis=1)
                nearest = int(np.argmin(deltas))
                selected = int(planner.route_index)
                suffix_start = route[0][0].location
                suffix_distances = np.linalg.norm(positions[:, :2] - np.array([suffix_start.x, suffix_start.y]), axis=1)
                observation['planner_alignment'] = {
                    'selected_index': selected, 'global_nearest_index': nearest,
                    'suffix_start_index': int(np.argmin(suffix_distances)),
                    'selected_distance_xy_m': float(deltas[selected]), 'global_nearest_distance_xy_m': float(deltas[nearest]),
                    'selected_point_world': plain(positions[selected]), 'global_nearest_point_world': plain(positions[nearest]),
                    'points_per_meter': int(planner.points_per_meter), 'extra_route_length': int(planner.extra_route_length),
                    'initialization': planner_calls[0] if planner_calls else None,
                    'scope': 'diagnostic nearest route point may be ambiguous at crossings'}
                diagnostic_data.append(observation)
                return data
            adapter.agent.save = observed_save
        if world.get_snapshot().frame != frame:
            raise RuntimeError('world advanced during PDM initialization')
        send(stream, {'status': 'ready', 'frame': frame, 'provenance': adapter.provenance})
        previous_frame = frame - 1
        original_setup = None
        planner_calls = []
        if diagnostic:
            from privileged_route_planner import PrivilegedRoutePlanner
            original_setup = PrivilegedRoutePlanner.setup_route
            def diagnostic_setup(planner, plan, w, m, parking_exit, vehicle_loc):
                result = original_setup(planner, plan, w, m, False, vehicle_loc)
                before = int(planner.route_index)
                chosen = before
                selection = None
                if reanchor:
                    start = plan[0][0].location
                    try:
                        selection = diagnostic_reanchor_index(planner.route_points, (start.x, start.y),
                                                              (vehicle_loc.x, vehicle_loc.y), int(planner.points_per_meter))
                    except ValueError as exc:
                        raise TakeoverRefused('off_route', str(exc))
                    chosen = selection['index']
                    planner.route_index = chosen
                    planner.last_route_index = chosen
                planner_calls.append({'inferred_parking_exit': bool(parking_exit), 'used_parking_exit': False,
                                      'index_before': before, 'index_after': chosen, 'reanchored': reanchor,
                                      'selection': selection})
                return result
            PrivilegedRoutePlanner.setup_route = diagnostic_setup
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
            if diagnostic:
                diagnostic_data.clear()
                vehicle_input_observer.samples.clear()
                walker_forecast_observer.samples.clear()
            try:
                control = adapter.run_step({'imu': (frame, np.asarray(imu, dtype=np.float64))}, timestamp)
            finally:
                if original_setup is not None:
                    PrivilegedRoutePlanner.setup_route = original_setup
                    original_setup = None
            if diagnostic and len(planner_calls) != 1:
                raise RuntimeError('diagnostic PDM initialization did not call planner once')
            if world.get_snapshot().frame != frame:
                raise RuntimeError('world advanced during PDM inference')
            if diagnostic and len(diagnostic_data) != 1:
                raise RuntimeError('diagnostic PDM observations missing or ambiguous')
            if diagnostic:
                if len(vehicle_input_observer.samples) != 1:
                    raise RuntimeError('diagnostic PDM vehicle input missing or ambiguous')
                diagnostic_data[0]['vehicle_inputs'] = vehicle_input_observer.samples[0]
                diagnostic_data[0]['walker_forecast'] = single_walker_forecast(
                    walker_forecast_observer.samples, bool(scenario_entries))
            send(stream, {'status': 'control', 'frame': frame, 'control': control_dict(control),
                          'diagnostic': diagnostic_data[0] if diagnostic else None})
            previous_frame = frame
    except Exception as exc:
        traceback.print_exc()
        try:
            send(stream, {'status': 'refused', 'code': exc.code, 'message': str(exc)} if isinstance(exc, TakeoverRefused) else
                 {'status': 'error', 'message': '{}: {}'.format(type(exc).__name__, exc)})
        except Exception:
            pass
        raise
    finally:
        if adapter is not None:
            adapter.close()
        stream.close()


if __name__ == '__main__':
    main()
