#!/usr/bin/env python3
"""Controlled VAD source with a synthetic callback selecting a rolling checkpoint.

This exercises the real feedback trigger adapter and checkpoint coordinator.
The injected lane event is synthetic; no Bench2Drive scenario is reconstructed.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import random
import sys
import tempfile
import uuid

from probe_vad_checkpoint_source import (ROOT, carla, cv2, np, six, navigation, reactive, multi, common,
    CarlaDataProvider, digest, route_for_ego, serialize_dense_route, control_dict, store_frame, NAMES)
from probe_feedback_checkpoint import SyntheticLaneEvent
import checkpoint_rolling
from feedback_pipeline.carla_triggers import CarlaTriggerAdapter
from feedback_pipeline.checkpoint_events import CheckpointEvents
from feedback_pipeline.contracts import Anchor, CollectionRun, EventWindow, TrainingRound, Trigger
from feedback_pipeline.rolling_event_selection import select_event_window
from feedback_pipeline.store import FeedbackStore


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', required=True)
    p.add_argument('--checkpoint', required=True)
    p.add_argument('--port', required=True, type=int)
    p.add_argument('--tm-port', required=True, type=int)
    p.add_argument('--lookback-seconds', type=float, default=1.0)
    p.add_argument('--checkpoint-interval-seconds', type=float, default=.5)
    p.add_argument('--event-tick', type=int, default=50)
    p.add_argument('--history-ticks', type=int, default=20)
    p.add_argument('--continuation-ticks', type=int, default=60)
    p.add_argument('--total-vad-ticks', type=int, default=90)
    args = p.parse_args()
    if (not 1 <= args.event_tick < args.total_vad_ticks <= 120 or
            not 0 <= args.history_ticks <= 40 or not 1 <= args.continuation_ticks <= 100):
        p.error('invalid bounded tick counts')
    if (not math.isfinite(args.lookback_seconds) or args.lookback_seconds < 0 or
            not math.isfinite(args.checkpoint_interval_seconds) or args.checkpoint_interval_seconds <= 0):
        p.error('lookback must be nonnegative and checkpoint interval positive and finite')
    checkpoint = Path(args.checkpoint).resolve(strict=True)
    config = ROOT / 'adzoo/vad/configs/VAD/VAD_base_e2e_b2d.py'
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    os.environ['IS_BENCH2DRIVE'] = '1'
    os.environ['B2D_TELEMETRY'] = '0'
    os.environ.pop('SAVE_PATH', None)
    random.seed(0)
    np.random.seed(0)
    report = {'scope': 'controlled real VAD source with synthetic callback; no Bench2Drive ScenarioRunner',
              'failure': None, 'training_ready': False,
              'limitations': ['synthetic lane event, not an observed infraction', 'synthetic route and controlled scene',
                              'bounded test capture, not a production rolling image buffer',
                              'prefix reconstruction, not native simulator or sensor state',
                              'anchor not yet replay verified']}
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    initial = client.get_world().get_settings()
    actors, sensors, tm, agent, coordinator = {}, {}, None, None, None
    try:
        with tempfile.TemporaryDirectory(prefix='vad-rolling-import-') as overlay:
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
            agent.get_metric_info = lambda: {}
            with FeedbackStore(output / 'feedback_data') as store:
                round_id, run_id = uuid.uuid4().hex, uuid.uuid4().hex
                store.save(TrainingRound(round_id, policy_checkpoint={'path': str(checkpoint), 'sha256': digest(checkpoint)},
                                         configuration={'config_sha256': digest(config), 'scope': report['scope']}),
                           CollectionRun(run_id, round_id=round_id, simulator={'map': 'Town01'},
                                         seeds={'traffic_manager': 17, 'python': 0, 'numpy': 0, 'torch': 0},
                                         scenario={'synthetic': True}))
                print('Starting controlled VAD scene and rolling checkpoint buffer', flush=True)
                world, guard, specs, actors, tm = reactive.setup(client, 'Town01', args.tm_port, 17)
                CarlaDataProvider.set_client(client)
                CarlaDataProvider.set_world(world)
                for actor in actors.values():
                    CarlaDataProvider.register_actor(actor)
                CarlaDataProvider.on_carla_tick()
                configs, nav_config = six.camera_configs(), navigation.navigation_config()
                sensors, queues, nav_queues = navigation.start_sensors(world, actors, configs, nav_config, six)
                weather = common.get_weather(world)
                reactive.SameEpisodeTrafficCheckpoint = navigation.NavigationCheckpoint
                original_prepare = reactive.prepare_running_checkpoint
                def prepare_with_sensors(*positional, **keyword):
                    recipe, slot = original_prepare(*positional, **keyword)
                    recipe['experimental_cameras'] = configs
                    recipe['experimental_navigation'] = nav_config
                    return recipe, slot
                reactive.prepare_running_checkpoint = prepare_with_sensors
                backend = checkpoint_rolling.ReactivePrefixBuffer(world,
                    interval_seconds=args.checkpoint_interval_seconds, before_seconds=args.lookback_seconds,
                    max_checkpoints=12, max_bytes=128 * 1024 * 1024)
                emitted = []
                coordinator = CheckpointEvents(world, backend, {'client': client, 'traffic_manager': tm,
                    'actors': actors, 'guard': guard, 'specs': specs, 'seed': 17, 'initial_weather': weather}, emitted.append)
                adapter = CarlaTriggerAdapter(str(output / 'feedback_triggers.jsonl'))
                adapter.reset({'scenario': 'controlled-vad', 'synthetic_trigger': True})
                adapter.on_trigger = coordinator.trigger
                previous = {'brake': 1.0}
                for _ in range(8):
                    obs, pixels, values = navigation.step(client, world, actors, previous, queues, nav_queues, six)
                    CarlaDataProvider.on_carla_tick()
                    coordinator.observe(previous)
                gps, route = route_for_ego(world, actors['expert'])
                route_distance = actors['expert'].get_location().distance(route[0][0].location)
                if route_distance > 5.0:
                    raise RuntimeError('synthetic route does not start near the ego')
                route_data = serialize_dense_route(gps, route)
                agent.set_global_plan(gps, route)
                frames = []
                for index in range(args.total_vad_ticks + 1):
                    if index % 10 == 0:
                        print('VAD inference frame {} of {}'.format(index, args.total_vad_ticks), flush=True)
                    snapshot = world.get_snapshot()
                    prior = [control_dict(c) for c in agent.prev_control_cache]
                    inputs = {name: (snapshot.frame, cv2.cvtColor(pixels[name], cv2.COLOR_BGR2BGRA)) for name in NAMES}
                    inputs.update({'GPS': (snapshot.frame, np.asarray(values['GPS'], dtype=np.float64)),
                        'IMU': (snapshot.frame, np.asarray(values['IMU'], dtype=np.float64)),
                        'SPEED': (snapshot.frame, {'speed': np.float64(values['SPEED'][0])})})
                    control = agent.run_step(inputs, snapshot.timestamp.elapsed_seconds)
                    if world.get_snapshot().frame != snapshot.frame:
                        raise RuntimeError('world advanced during VAD inference')
                    action = control_dict(control)
                    frames.append(store_frame(store, run_id, snapshot, obs, pixels, values, previous,
                                              action, agent.pid_metadata, prior))
                    if index == args.event_tick:
                        adapter.benchmark_event(SyntheticLaneEvent(), 'updated', snapshot.frame,
                                                snapshot.timestamp.elapsed_seconds)
                    if index == args.total_vad_ticks:
                        break
                    obs, pixels, values = navigation.step(client, world, actors, action, queues, nav_queues, six)
                    CarlaDataProvider.on_carla_tick()
                    coordinator.observe(action)
                    previous = action
                coordinator.close(); coordinator = None
                if len(emitted) != 1:
                    raise RuntimeError('expected one accepted synthetic callback')
                event = emitted[0]
                selected = event.get('_checkpoint', {})
                if selected.get('status') != 'captured':
                    raise RuntimeError('rolling checkpoint not selected: {}'.format(selected.get('reason')))
                if hashlib.sha256(selected['recipe_bytes']).hexdigest() != selected['sha256']:
                    raise RuntimeError('selected checkpoint digest differs')
                if not (args.lookback_seconds - 1e-6 <= selected['actual_before_seconds'] <=
                        args.lookback_seconds + args.checkpoint_interval_seconds + 0.05 + 1e-6):
                    raise RuntimeError('selected checkpoint lookback is outside the configured cadence')
                chosen, history, anchor_frame, trigger_frame = select_event_window(
                    frames, selected['frame'], event['frame'], args.history_ticks, args.continuation_ticks)
                checkpoint_metadata = {key: value for key, value in selected.items() if key != 'recipe_bytes'}
                trigger = Trigger(uuid.uuid4().hex, run_id=run_id, frame_id=trigger_frame.id,
                                  trigger_type=event['type'], evidence=event['evidence'],
                                  metadata={'simulator_checkpoint': checkpoint_metadata,
                                            'processing_time_seconds': event['simulation_time_seconds']})
                anchor = Anchor(uuid.uuid4().hex, trigger_id=trigger.id, frame_id=anchor_frame.id,
                    observation_history=[frame.id for frame in history],
                    metadata={'replay_verified': False, 'lookback_seconds': selected['actual_before_seconds'],
                              'selection': 'trigger-selected rolling checkpoint',
                              'simulator_checkpoint': checkpoint_metadata},
                    artifacts={'simulator_checkpoint': store.put_artifact(selected['recipe_bytes'], 'application/json'),
                               'dense_route': store.put_artifact(json.dumps(route_data, allow_nan=False).encode(), 'application/json')})
                window = EventWindow(uuid.uuid4().hex, trigger_id=trigger.id, status='complete',
                    frame_ids=[frame.id for frame in chosen],
                    actual_before_seconds=trigger_frame.simulation_time_seconds-chosen[0].simulation_time_seconds,
                    actual_after_seconds=chosen[-1].simulation_time_seconds-trigger_frame.simulation_time_seconds)
                store.save(trigger, anchor, window)
                report.update(anchor_id=anchor.id, trigger_id=trigger.id, window_id=window.id,
                    event_type=trigger.trigger_type, synthetic_event=trigger.evidence.get('details', {}).get('synthetic'),
                    accepted_callbacks=len(emitted), checkpoint_interval_seconds=args.checkpoint_interval_seconds,
                    requested_lookback_seconds=args.lookback_seconds, actual_lookback_seconds=selected['actual_before_seconds'],
                    source_frames=len(chosen), history_frames=len(history), continuation_ticks=args.continuation_ticks,
                    captured_frames=len(frames), camera_images=len(frames)*len(NAMES),
                    selected_anchor_frame=anchor_frame.frame_number, trigger_frame=trigger_frame.frame_number,
                    checkpoint_sha256=anchor.artifacts['simulator_checkpoint'].digest,
                    native_vehicle_checkpoints=sorted(json.loads(selected['recipe_bytes'])['rolling_vehicle_checkpoints']),
                    model_checkpoint_sha256=digest(checkpoint), config_sha256=digest(config),
                    route_points=len(route_data), route_start_distance_m=route_distance, anchor_replay_verified=False)
                (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
                print(json.dumps(report, indent=2), flush=True)
    except Exception as exc:
        report['failure'] = {'type': type(exc).__name__, 'message': str(exc)}
        (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
        raise
    finally:
        if coordinator is not None:
            coordinator.close()
        if agent is not None and hasattr(agent, 'model'):
            agent.destroy()
        multi.stop_cameras(sensors)
        reactive.close(tm, actors, args.tm_port)
        client.get_world().apply_settings(initial)


if __name__ == '__main__':
    main()
