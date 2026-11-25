#!/usr/bin/env python3
"""Drive a restricted six-camera CARLA scenario with the real VAD agent.

The route and trigger are synthetic and there is no ScenarioRunner. This does
not enable checkpointing for production Bench2Drive runs.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import random
import sys
import tempfile
import uuid

ROOT = Path(__file__).resolve().parents[1]
BENCH = Path(os.environ.get('BENCH2DRIVE_ROOT', '/home/casko/phd-code/Bench2Drive'))
CARLA_ROOT = Path(os.environ.get('CARLA_CHECKPOINT_ROOT', '/home/casko/phd-code/carla-casko/deterministic-cpt'))
sys.path[:0] = [str(ROOT), str(BENCH / 'leaderboard'), str(BENCH / 'scenario_runner'),
                str(CARLA_ROOT / 'checkpoint-workspace/scripts'), str(CARLA_ROOT / 'PythonAPI/examples'),
                str(CARLA_ROOT / 'PythonAPI/carla')]
import carla
import cv2
import numpy as np
import checkpoint_multicamera_experiment as multi
import checkpoint_navigation_experiment as navigation
import checkpoint_scenario_bundle as common
import checkpoint_six_camera_experiment as six
import checkpoint_tm_prefix_reconstruction as reactive
from feedback_pipeline.carla_windows import plain
from feedback_pipeline.controlled_route import freeze_control_prefix, serialize_dense_route
from feedback_pipeline.controlled_window import validate_window_ticks
from feedback_pipeline.contracts import Anchor, CollectionRun, EventWindow, Frame, TrainingRound, Trigger
from feedback_pipeline.store import FeedbackStore
from leaderboard.utils.route_manipulation import interpolate_trajectory
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider

NAMES = tuple(s['id'] for s in six.camera_configs())


def digest(path):
    h = hashlib.sha256()
    with open(path, 'rb') as stream:
        for chunk in iter(lambda: stream.read(8 * 1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


def control_dict(control):
    return {name: getattr(control, name) for name in
            ('throttle', 'steer', 'brake', 'hand_brake', 'reverse', 'manual_gear_shift', 'gear')}


def route_for_ego(world, ego):
    start = world.get_map().get_waypoint(ego.get_location())
    if start is None:
        raise RuntimeError('ego has no driving waypoint')
    end = start
    for _ in range(55):
        options = end.next(2.0)
        if not options:
            break
        end = options[0]
    gps, world_route = interpolate_trajectory([start.transform.location, end.transform.location])
    if len(gps) < 20 or len(gps) != len(world_route):
        raise RuntimeError('synthetic route is too short')
    return gps, world_route


def store_frame(store, run_id, snapshot, observed, pixels, values, previous_action, next_action, vad_output, previous_controls):
    artifacts = {}
    if set(pixels) != set(NAMES):
        raise ValueError('source camera set differs')
    for name in NAMES:
        image = pixels[name]
        if image.shape != (900, 1600, 3) or image.dtype != np.uint8:
            raise ValueError('invalid source camera image')
        ok, encoded = cv2.imencode('.png', image)
        if not ok:
            raise RuntimeError('could not encode source camera')
        artifacts[name] = store.put_artifact(encoded.tobytes(), 'image/png')
    number = snapshot.frame
    frame = Frame('{}:{}'.format(run_id, number), run_id=run_id, frame_number=number,
        simulation_time_seconds=snapshot.timestamp.elapsed_seconds,
        coordinate_frames={'states': 'CARLA world'}, ego_state=observed['states']['expert'],
        actor_states=[observed['states']['traffic']],
        policy_context={'sampled_simulation': observed, 'applied_control': previous_action,
                        'action_for_next_tick': next_action, 'planned_trajectories': plain(vad_output),
                        'previous_controls': previous_controls,
                        'navigation': {name: {'frame': number, 'values': value} for name, value in values.items()}},
        metadata={'sensor_frames': {name: number for name in NAMES}}, artifacts=artifacts)
    store.save(frame)
    return frame


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', required=True)
    p.add_argument('--checkpoint', required=True)
    p.add_argument('--port', required=True, type=int)
    p.add_argument('--tm-port', required=True, type=int)
    p.add_argument('--warmup-vad-ticks', type=int, default=3)
    p.add_argument('--history-ticks', type=int, default=0, help='record VAD observations before the anchor')
    p.add_argument('--lookback-ticks', type=int, default=5)
    p.add_argument('--post-anchor-ticks', type=int, default=10)
    args = p.parse_args()
    try:
        validate_window_ticks(args.warmup_vad_ticks, args.lookback_ticks, args.post_anchor_ticks, args.history_ticks)
    except ValueError as exc:
        p.error(str(exc))
    checkpoint = Path(args.checkpoint).resolve(strict=True)
    config = ROOT / 'adzoo/vad/configs/VAD/VAD_base_e2e_b2d.py'
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    os.environ['IS_BENCH2DRIVE'] = '1'
    os.environ['B2D_TELEMETRY'] = '0'
    os.environ.pop('SAVE_PATH', None)
    random.seed(0)
    np.random.seed(0)
    report = {'scope': 'controlled real VAD source; synthetic route and trigger, no Bench2Drive ScenarioRunner',
              'failure': None, 'training_ready': False,
              'limitations': ['scripted initialization and synthetic trigger/route',
                              'no ScenarioRunner or live benchmark event',
                              'sensor and simulator internals not serialized',
                              'VAD original state not restored in the expert continuation',
                              'checkpoint not yet replay verified']}
    actors, sensors, tm, agent = {}, {}, None, None
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    initial = client.get_world().get_settings()
    try:
        with tempfile.TemporaryDirectory(prefix='vad-controlled-import-') as overlay:
            os.symlink(str(ROOT), str(Path(overlay) / 'Bench2DriveZoo'))
            sys.path.insert(0, overlay)
            import torch
            from team_code.vad_b2d_agent import VadAgent
            torch.manual_seed(0)
            torch.cuda.manual_seed_all(0)
            torch.backends.cudnn.benchmark = False
            torch.backends.cudnn.deterministic = True
            print('Loading VAD checkpoint', flush=True)
            agent = VadAgent.__new__(VadAgent)
            agent.setup(str(config) + '+' + str(checkpoint))
            # This controlled scene has no leaderboard scenario or metric manager.
            agent.get_metric_info = lambda: {}
            with FeedbackStore(output / 'feedback_data') as store:
                round_id, run_id = uuid.uuid4().hex, uuid.uuid4().hex
                store.save(TrainingRound(round_id, policy_checkpoint={'path': str(checkpoint), 'sha256': digest(checkpoint)},
                                         configuration={'config_sha256': digest(config), 'scope': report['scope']}),
                           CollectionRun(run_id, round_id=round_id, simulator={'map': 'Town01'},
                                         seeds={'traffic_manager': 17, 'python': 0, 'numpy': 0, 'torch': 0},
                                         scenario={'synthetic': True}))
                print('Starting controlled VAD source scene', flush=True)
                world, guard, specs, actors, tm = reactive.setup(client, 'Town01', args.tm_port, 17)
                CarlaDataProvider.set_client(client)
                CarlaDataProvider.set_world(world)
                for actor in actors.values():
                    CarlaDataProvider.register_actor(actor)
                CarlaDataProvider.on_carla_tick()
                configs, nav_config = six.camera_configs(), navigation.navigation_config()
                sensors, queues, nav_queues = navigation.start_sensors(world, actors, configs, nav_config, six)
                initial_weather = common.get_weather(world)
                prefix = []
                for _ in range(8):
                    action = {'brake': 1.0}
                    obs, pixels, values = navigation.step(client, world, actors, action, queues, nav_queues, six)
                    prefix.append(action)
                    CarlaDataProvider.on_carla_tick()
                # Actor location is not populated reliably immediately after spawn.
                # Build the route only after synchronous physics ticks have run.
                gps, route = route_for_ego(world, actors['expert'])
                route_start_distance = actors['expert'].get_location().distance(route[0][0].location)
                if route_start_distance > 5.0:
                    raise RuntimeError('synthetic route does not start near the ego')
                route_data = serialize_dense_route(gps, route)
                agent.set_global_plan(gps, route)
                previous_action = prefix[-1]
                source_frames = []
                recipe = None
                for index in range(args.warmup_vad_ticks + args.post_anchor_ticks + 1):
                    if index % 10 == 0:
                        print('VAD inference frame {} of {}'.format(index, args.warmup_vad_ticks + args.post_anchor_ticks), flush=True)
                    snapshot = world.get_snapshot()
                    prior = [control_dict(c) for c in agent.prev_control_cache]
                    input_data = {name: (snapshot.frame, cv2.cvtColor(pixels[name], cv2.COLOR_BGR2BGRA)) for name in NAMES}
                    input_data.update({'GPS': (snapshot.frame, np.asarray(values['GPS'], dtype=np.float64)),
                        'IMU': (snapshot.frame, np.asarray(values['IMU'], dtype=np.float64)),
                        'SPEED': (snapshot.frame, {'speed': np.float64(values['SPEED'][0])})})
                    control = agent.run_step(input_data, snapshot.timestamp.elapsed_seconds)
                    if world.get_snapshot().frame != snapshot.frame:
                        raise RuntimeError('world advanced during VAD inference')
                    action = control_dict(control)
                    if index == args.warmup_vad_ticks:
                        reactive.SameEpisodeTrafficCheckpoint = navigation.NavigationCheckpoint
                        recipe, _ = reactive.prepare_running_checkpoint(client, world, tm, actors, guard, specs, 17, freeze_control_prefix(prefix), initial_weather)
                        recipe['experimental_cameras'], recipe['experimental_navigation'] = configs, nav_config
                    if index >= args.warmup_vad_ticks - args.history_ticks:
                        source_frames.append(store_frame(store, run_id, snapshot, obs, pixels, values, previous_action,
                                                         action, agent.pid_metadata, prior))
                    if index == args.warmup_vad_ticks + args.post_anchor_ticks:
                        break
                    obs, pixels, values = navigation.step(client, world, actors, action, queues, nav_queues, six)
                    CarlaDataProvider.on_carla_tick()
                    prefix.append(action)
                    previous_action = action
                if recipe is None or len(source_frames) != args.history_ticks + args.post_anchor_ticks + 1 or any(
                        b.frame_number != a.frame_number + 1 for a, b in zip(source_frames, source_frames[1:])):
                    raise RuntimeError('source frames or checkpoint are incomplete')
                anchor_frame = source_frames[args.history_ticks]
                trigger_frame = source_frames[args.history_ticks + args.lookback_ticks]
                trigger = Trigger(uuid.uuid4().hex, run_id=run_id, frame_id=trigger_frame.id,
                                  trigger_type='synthetic', evidence={'scope': report['scope']})
                anchor = Anchor(uuid.uuid4().hex, trigger_id=trigger.id, frame_id=anchor_frame.id,
                    observation_history=[frame.id for frame in source_frames[:args.history_ticks]],
                    metadata={'replay_verified': False, 'lookback_seconds': trigger_frame.simulation_time_seconds-anchor_frame.simulation_time_seconds},
                    artifacts={'simulator_checkpoint': store.put_artifact(json.dumps(recipe, allow_nan=False).encode(), 'application/json'),
                               'dense_route': store.put_artifact(json.dumps(route_data, allow_nan=False).encode(), 'application/json')})
                window = EventWindow(uuid.uuid4().hex, trigger_id=trigger.id, status='complete',
                    frame_ids=[frame.id for frame in source_frames],
                    requested_before_seconds=(args.history_ticks + args.lookback_ticks) * 0.05,
                    requested_after_seconds=(args.post_anchor_ticks - args.lookback_ticks) * 0.05,
                    actual_before_seconds=trigger_frame.simulation_time_seconds-source_frames[0].simulation_time_seconds,
                    actual_after_seconds=source_frames[-1].simulation_time_seconds-trigger_frame.simulation_time_seconds)
                store.save(trigger, anchor, window)
                report.update(anchor_id=anchor.id, trigger_id=trigger.id, window_id=window.id,
                    source_frame_count=len(source_frames), camera_images=len(NAMES)*len(source_frames),
                    warmup_vad_ticks=args.warmup_vad_ticks, pre_anchor_history_frames=args.history_ticks,
                    lookback_seconds=anchor.metadata['lookback_seconds'],
                    model_checkpoint_sha256=digest(checkpoint), config_sha256=digest(config), route_points=len(route_data), route_start_distance_m=route_start_distance,
                    lat_ref=float(agent.lat_ref), lon_ref=float(agent.lon_ref),
                    vad_actions=[frame.policy_context['action_for_next_tick'] for frame in source_frames],
                    anchor_replay_verified=False)
                (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
                print(json.dumps({key: value for key, value in report.items() if key != 'vad_actions'}, indent=2), flush=True)
    except Exception as exc:
        report['failure'] = {'type': type(exc).__name__, 'message': str(exc)}
        (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
        raise
    finally:
        if agent is not None and hasattr(agent, 'model'):
            agent.destroy()
        multi.stop_cameras(sensors)
        reactive.close(tm, actors, args.tm_port)
        client.get_world().apply_settings(initial)


if __name__ == '__main__':
    main()
