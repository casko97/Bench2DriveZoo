#!/usr/bin/env python3
"""Controlled PDM-Lite takeover of a saved experimental feedback checkpoint.

This uses a synthetic, manually controlled source scenario and a synthetic
route; it is not a VAD rollout or a Bench2Drive scenario. Run in the isolated
PDM environment on a dedicated checkpoint-enabled CARLA server.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import random
import subprocess
import sys
import uuid

ROOT = Path(__file__).resolve().parents[1]
GARAGE = Path(os.environ.get('CARLA_GARAGE_ROOT', '/home/casko/phd-code/Bench2DriveZoo-pdm-light/downloads/carla_garage'))
CARLA_ROOT = Path(os.environ.get('CARLA_CHECKPOINT_ROOT', '/home/casko/phd-code/carla-casko/deterministic-cpt'))
sys.path[:0] = [str(ROOT), str(CARLA_ROOT / 'checkpoint-workspace/scripts'), str(CARLA_ROOT / 'PythonAPI/examples'),
                str(GARAGE / 'team_code'), str(GARAGE / 'leaderboard_autopilot'),
                str(GARAGE / 'scenario_runner_autopilot'), str(CARLA_ROOT / 'PythonAPI/carla')]
import carla
import numpy as np
import checkpoint_fixed_props as fixed_props
import checkpoint_multicamera_experiment as multi
import checkpoint_navigation_experiment as navigation
import checkpoint_rolling_camera_experiment as camera
import checkpoint_tm_prefix_reconstruction as reactive
from autopilot import AutoPilot
from leaderboard.utils.route_manipulation import interpolate_trajectory
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from feedback_pipeline.contracts import Correction, Rerun, Validation
from feedback_pipeline.expert_observations import save_expert_observations
from feedback_pipeline.multicamera_checkpoint_replay import load_multicamera_window
from feedback_pipeline.navigation_checkpoint_replay import load_navigation_frames
from feedback_pipeline.pdm_lite import PdmLiteAdapter
from feedback_pipeline.store import FeedbackStore

EXPECTED_REVISION = '48e6a6dbcb133220333bd65e242fbc2b492bb15b'
NAMES = ('CAM_FRONT', 'CAM_FRONT_LEFT')
HISTORY = 10


def control_dict(control):
    return {key: getattr(control, key) for key in ('steer', 'throttle', 'brake', 'hand_brake', 'reverse', 'manual_gear_shift', 'gear')}


def file_digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def route_for_ego(world, ego):
    """Create a controlled forward route, not a recovered benchmark route."""
    start = world.get_map().get_waypoint(ego.get_location())
    if start is None:
        raise RuntimeError('ego is not near a driving waypoint')
    current = start
    for _ in range(55):
        candidates = current.next(2.0)
        if not candidates:
            break
        current = candidates[0]
    gps, route = interpolate_trajectory([start.transform.location, current.transform.location])
    if len(route) < 20 or len(gps) != len(route):
        raise RuntimeError('controlled expert route is too short')
    return gps, route


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--feedback-data', required=True)
    p.add_argument('--anchor', required=True)
    p.add_argument('--output', required=True)
    p.add_argument('--port', type=int, required=True)
    p.add_argument('--tm-port', type=int, required=True)
    p.add_argument('--ticks', type=int, default=120)
    args = p.parse_args()
    if args.ticks < 1:
        p.error('--ticks must be positive')
    revision = subprocess.check_output(['git', '-C', str(GARAGE), 'rev-parse', 'HEAD'], text=True).strip()
    if revision != EXPECTED_REVISION:
        raise RuntimeError('CARLA Garage revision differs from the validated PDM-Lite revision')
    if subprocess.check_output(['git', '-C', str(GARAGE), 'status', '--porcelain', '--untracked-files=no'], text=True).strip():
        raise RuntimeError('CARLA Garage tracked files have local changes')
    with FeedbackStore(args.feedback_data) as store:
        loaded = load_multicamera_window(store, args.anchor, NAMES, HISTORY)
        anchor, frames, recipe, source_images, source_samples, source_actions = loaded
        load_navigation_frames(frames)
        if not anchor.metadata.get('replay_verified'):
            raise ValueError('checkpoint must first pass controlled state replay validation')
        if args.ticks > len(source_actions):
            raise ValueError('requested takeover exceeds the original saved continuation')
    reactive.validate_recipe(recipe, allow_experimental_camera=True)
    multi.validate_camera_configs(recipe.get('experimental_cameras'))
    navigation.validate_navigation_config(recipe.get('experimental_navigation'))
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    os.chdir(str(GARAGE))  # Garage resolves its speed-limit assets relative to its checkout.
    os.environ['DATAGEN'] = '0'
    os.environ['DEBUG_CHALLENGE'] = '0'
    os.environ.pop('SAVE_PATH', None)
    random.seed(0)
    np.random.seed(0)
    print('Connecting to dedicated CARLA server', flush=True)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    original = client.get_world().get_settings()
    print('Reconstructing controlled checkpoint', flush=True)
    actors, tm, sensors, adapter = {}, None, {}, None
    old_get_hero = CarlaDataProvider.get_hero_actor
    report = {'scope': 'controlled synthetic source and synthetic route; not a VAD or Bench2Drive event',
              'anchor_id': anchor.id, 'checkpoint_sha256': anchor.artifacts['simulator_checkpoint'].digest,
              'expert_revision': revision, 'requested_ticks': args.ticks, 'failure': None,
              'correction_validation': 'pending', 'active_scenarios': [],
              'limitations': ['source controls are scripted, not VAD', 'route is generated locally, not recorded benchmark route',
                              'no ScenarioRunner state', 'correction safety and route adherence are not yet validated']}
    try:
        world, guard, specs, actors, tm = reactive.setup(client, recipe['map'], args.tm_port, recipe['tm_seed'],
            recipe['actors'], recipe['initial_weather'], recipe.get('tm_config'))
        if fixed_props.canonical(guard['records']) != recipe['fixed_props']:
            raise RuntimeError('fixed props differ')
        sensors, queues, nav_queues = navigation.start_sensors(world, actors, recipe['experimental_cameras'],
                                                              recipe['experimental_navigation'])
        obs, pixels, values = None, None, None
        for action in recipe['prefix']:
            obs, pixels, values = navigation.step(client, world, actors, action, queues, nav_queues)
        slot = navigation.NavigationCheckpoint(client, world, tm, actors, guard)
        slot.capture()
        if reactive.boundary(world, actors, reactive.traffic_labels(specs)) != recipe['boundary']:
            raise RuntimeError('reconstructed checkpoint boundary differs')
        report['boundary_exact'] = True
        print('Checkpoint boundary matched; initializing PDM-Lite', flush=True)
        snapshot = world.get_snapshot()
        anchor_frame = snapshot.frame
        CarlaDataProvider.set_client(client)
        CarlaDataProvider.set_world(world)
        for actor in actors.values():
            CarlaDataProvider.register_actor(actor)
        CarlaDataProvider.on_carla_tick()
        # The restricted checkpoint source has no hero role attribute. Bind the
        # explicitly selected ego only for this process; do not alter world actors.
        CarlaDataProvider.get_hero_actor = staticmethod(lambda: actors['expert'])
        gps, route = route_for_ego(world, actors['expert'])
        adapter = PdmLiteAdapter(AutoPilot, CarlaDataProvider, config_path='', route_index=0,
            world=world, ego=actors['expert'], gps_route=gps, world_route=route,
            scenario_state=[], provenance={'revision': revision}, traffic_manager=tm)
        if world.get_snapshot().frame != anchor_frame:
            raise RuntimeError('world advanced during expert initialization')
        start = actors['expert'].get_location()
        report['route_points'] = len(route)
        report['python_seed'] = 0
        report['numpy_seed'] = 0
        report['expert_file_sha256'] = {name: file_digest(GARAGE / name) for name in
            ('team_code/autopilot.py', 'team_code/config.py',
             'team_code/speed_limits/{}_speed_limits.npy'.format(recipe['map']))}
        report['navigation_configuration'] = recipe['experimental_navigation']
        route_data = [{'location': {'x': transform.location.x, 'y': transform.location.y, 'z': transform.location.z},
                       'rotation': {'pitch': transform.rotation.pitch, 'yaw': transform.rotation.yaw,
                                    'roll': transform.rotation.roll},
                       'road_option': int(option.value)} for transform, option in route]
        route_bytes = json.dumps(route_data, allow_nan=False).encode('utf-8')
        (output / 'expert_route.json').write_bytes(route_bytes)
        report['start_speed_mps'] = actors['expert'].get_velocity().length()
        report['route_start_distance_m'] = start.distance(route[0][0].location)
        expert_frames = {name: [pixels[name]] for name in NAMES}
        trace = []
        timeline = [{'offset': 0, 'source_frame': frames[HISTORY].frame_number,
                     'replay_frame': anchor_frame,
                     'simulation_time_seconds': snapshot.timestamp.elapsed_seconds,
                     'state': obs, 'navigation': values, 'control_applied': None}]
        for index in range(args.ticks):
            current = world.get_snapshot()
            before = current.frame
            control = adapter.run_step({'imu': (before, values['IMU'])}, current.timestamp.elapsed_seconds)
            if world.get_snapshot().frame != before:
                raise RuntimeError('world advanced while expert computed control')
            command = control_dict(control)
            obs, pixels, values = navigation.step(client, world, actors, command, queues, nav_queues)
            CarlaDataProvider.on_carla_tick()
            for name in NAMES:
                expert_frames[name].append(pixels[name])
            trace.append({'offset': index + 1, 'source_frame': frames[HISTORY + index + 1].frame_number,
                          'replay_frame': world.get_snapshot().frame,
                          'simulation_time_seconds': world.get_snapshot().timestamp.elapsed_seconds,
                          'control': command,
                          'state': obs, 'navigation': values})
            timeline.append({'offset': index + 1, 'source_frame': frames[HISTORY + index + 1].frame_number,
                             'replay_frame': world.get_snapshot().frame,
                             'simulation_time_seconds': world.get_snapshot().timestamp.elapsed_seconds,
                             'state': obs, 'navigation': values, 'control_applied': command})
        report['ticks'] = len(trace)
        report['elapsed_seconds'] = args.ticks * world.get_settings().fixed_delta_seconds
        report['ego_displacement_m'] = start.distance(actors['expert'].get_location())
        report['min_center_distance_m'] = min(row['state']['center_distance_m'] for row in trace)
        report['expert_provenance'] = adapter.provenance
        for name in NAMES:
            original_images = source_images[name][HISTORY:HISTORY + args.ticks + 1]
            base = name.lower()
            camera.write_video(output / (base + '_original.mp4'), original_images, 'ORIGINAL SCRIPTED')
            camera.write_video(output / (base + '_pdm.mp4'), expert_frames[name], 'PDM-LITE')
            subprocess.run(['ffmpeg', '-v', 'error', '-n', '-i', str(output / (base + '_original.mp4')),
                '-i', str(output / (base + '_pdm.mp4')), '-filter_complex', 'hstack=inputs=2',
                '-c:v', 'libx264', '-crf', '18', '-pix_fmt', 'yuv420p',
                str(output / (base + '_side_by_side.mp4'))], check=True)
        trace_bytes = json.dumps(trace, allow_nan=False).encode('utf-8')
        (output / 'expert_trace.json').write_bytes(trace_bytes)
        report_bytes = json.dumps(report, indent=2, allow_nan=False).encode('utf-8')
        (output / 'report.json').write_bytes(report_bytes)
        print('Saving synchronized expert observations', flush=True)
        with FeedbackStore(args.feedback_data) as store:
            current = store.get(args.anchor)
            if current.artifacts['simulator_checkpoint'].digest != report['checkpoint_sha256']:
                raise RuntimeError('checkpoint changed during expert continuation')
            rerun = Rerun(uuid.uuid4().hex, anchor_id=args.anchor, status='pending',
                state_match=Validation(status='accepted', metrics={'boundary_exact': True}),
                simulator={'map': recipe['map'], 'scope': report['scope']},
                seeds={'traffic_manager': recipe['tm_seed']}, metadata={'route': 'synthetic', 'expert': adapter.provenance},
                artifacts={'report': store.put_artifact(report_bytes, 'application/json'),
                           'route': store.put_artifact(route_bytes, 'application/json')})
            observation_artifacts, observation_manifest = save_expert_observations(store, expert_frames, timeline)
            observation_artifacts['expert_trace'] = store.put_artifact(trace_bytes, 'application/json')
            correction = Correction(uuid.uuid4().hex, rerun_id=rerun.id, status='pending',
                provider={'name': 'PDM-Lite', **adapter.provenance},
                coordinate_frames={'states': 'CARLA world', 'controls': 'CARLA vehicle control'},
                validation=Validation(status='pending'),
                metadata={'observation_schema': observation_manifest['schema'],
                          'observation_frames': len(timeline), 'training_ready': False},
                artifacts=observation_artifacts)
            store.save(rerun, correction)
            (output / 'observation_manifest.json').write_bytes(
                store.read_artifact(observation_artifacts['observation_manifest']))
            report['rerun_id'], report['correction_id'] = rerun.id, correction.id
        (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
        print(json.dumps(report, indent=2), flush=True)
    except Exception as exc:
        report['failure'] = {'type': type(exc).__name__, 'message': str(exc)}
        (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
        raise
    finally:
        if adapter is not None:
            adapter.close()
        CarlaDataProvider.get_hero_actor = old_get_hero
        multi.stop_cameras(sensors)
        reactive.close(tm, actors, args.tm_port)
        client.get_world().apply_settings(original)


if __name__ == '__main__':
    main()
