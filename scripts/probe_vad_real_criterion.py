#!/usr/bin/env python3
"""Observe a real lane criterion during a controlled live VAD rollout.

This uses the existing feedback recorder and rolling checkpoint coordinator.
It does not enable checkpointing for production Bench2Drive scenarios.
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

from probe_vad_checkpoint_source import (ROOT, carla, cv2, np, six, navigation, reactive, multi, common,
    CarlaDataProvider, digest, route_for_ego, serialize_dense_route, control_dict, NAMES)
import checkpoint_rolling
from srunner.scenariomanager.scenarioatomics.atomic_criteria import OutsideRouteLanesTest
from srunner.scenariomanager.timer import GameTime
from srunner.scenariomanager.traffic_events import TrafficEvent
from feedback_pipeline.carla_triggers import CarlaTriggerAdapter
from feedback_pipeline.carla_windows import plain
from feedback_pipeline.checkpoint_events import CheckpointEvents
from feedback_pipeline.contracts import CollectionRun, TrainingRound
from feedback_pipeline.store import FeedbackStore
from feedback_pipeline.window_recorder import AsyncWindowRecorder, CapturedFrame


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', required=True)
    p.add_argument('--checkpoint', required=True)
    p.add_argument('--port', required=True, type=int)
    p.add_argument('--tm-port', required=True, type=int)
    p.add_argument('--ticks', type=int, default=90, help='maximum VAD-controlled ticks')
    args = p.parse_args()
    if not 1 <= args.ticks <= 200:
        p.error('ticks must be between 1 and 200')
    checkpoint = Path(args.checkpoint).resolve(strict=True)
    config = ROOT / 'adzoo/vad/configs/VAD/VAD_base_e2e_b2d.py'
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    os.environ['IS_BENCH2DRIVE'] = '1'
    os.environ['B2D_TELEMETRY'] = '0'
    os.environ.pop('SAVE_PATH', None)
    random.seed(0)
    np.random.seed(0)
    report = {'scope': 'controlled real VAD source with standalone lane criterion and bounded asynchronous recorder',
              'failure': None, 'training_ready': False,
              'limitations': ['synthetic route and controlled scene',
                              'prefix reconstruction, not native simulator or sensor state',
                              'standalone criterion; no full ScenarioRunner', 'any captured anchor requires replay verification']}
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    initial = client.get_world().get_settings()
    actors, sensors, tm, agent, coordinator, recorder = {}, {}, None, None, None, None
    original_set_dict = TrafficEvent.set_dict
    try:
        with tempfile.TemporaryDirectory(prefix='vad-bounded-import-') as overlay:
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
            print('Starting controlled VAD scene and bounded recorder', flush=True)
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
                recipe['experimental_cameras'], recipe['experimental_navigation'] = configs, nav_config
                return recipe, slot
            reactive.prepare_running_checkpoint = prepare_with_sensors
            backend = checkpoint_rolling.ReactivePrefixBuffer(world, interval_seconds=.5, before_seconds=1.,
                max_checkpoints=12, max_bytes=128 * 1024 * 1024)
            round_id, run_id = uuid.uuid4().hex, uuid.uuid4().hex
            round_data = TrainingRound(round_id, policy_checkpoint={'path': str(checkpoint), 'sha256': digest(checkpoint)},
                configuration={'config_sha256': digest(config), 'scope': report['scope'],
                               'source_mode': 'vad_standalone_lane_criterion'})
            run_data = CollectionRun(run_id, round_id=round_id, simulator={'map': 'Town01'},
                seeds={'traffic_manager': 17, 'python': 0, 'numpy': 0, 'torch': 0}, scenario={'synthetic': True})
            recorder = AsyncWindowRecorder(output / 'feedback_data', round_data, run_data,
                before=2.5, after=2., max_bytes=1536 * 1024 * 1024,
                max_raw_bytes=128 * 1024 * 1024, queue_size=4, max_pending=2)
            emitted = []
            def emit(event):
                emitted.append(event)
                recorder.trigger(event)
            coordinator = CheckpointEvents(world, backend, {'client': client, 'traffic_manager': tm,
                'actors': actors, 'guard': guard, 'specs': specs, 'seed': 17, 'initial_weather': weather}, emit)
            adapter = CarlaTriggerAdapter(str(output / 'feedback_triggers.jsonl'), global_mode='once')
            adapter.reset({'scenario': 'controlled-vad', 'standalone_criterion': True})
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
            GameTime.restart()
            GameTime.on_carla_tick(world.get_snapshot().timestamp)
            criterion = OutsideRouteLanesTest(actors['expert'], route)
            class ProbeEvents(list):
                def append(self, event):
                    super().append(event)
                    event._vad_criterion_probe = True
            criterion.events = ProbeEvents()
            def criterion_set_dict(event, dictionary):
                original_set_dict(event, dictionary)
                if getattr(event, '_vad_criterion_probe', False):
                    snap = world.get_snapshot()
                    adapter.benchmark_event(event, 'updated', GameTime.get_frame(), snap.timestamp.elapsed_seconds)
            TrafficEvent.set_dict = criterion_set_dict
            frames_processed = 0
            for index in range(args.ticks + 1):
                if index % 10 == 0:
                    print('VAD inference frame {} of {}'.format(index, args.ticks), flush=True)
                snapshot = world.get_snapshot()
                GameTime.on_carla_tick(snapshot.timestamp)
                criterion.update()
                prior = [control_dict(c) for c in agent.prev_control_cache]
                inputs = {name: (snapshot.frame, cv2.cvtColor(pixels[name], cv2.COLOR_BGR2BGRA)) for name in NAMES}
                inputs.update({'GPS': (snapshot.frame, np.asarray(values['GPS'], dtype=np.float64)),
                    'IMU': (snapshot.frame, np.asarray(values['IMU'], dtype=np.float64)),
                    'SPEED': (snapshot.frame, {'speed': np.float64(values['SPEED'][0])})})
                control = agent.run_step(inputs, snapshot.timestamp.elapsed_seconds)
                if world.get_snapshot().frame != snapshot.frame:
                    raise RuntimeError('world advanced during VAD inference')
                action = control_dict(control)
                context = {'sampled_simulation': obs, 'applied_control': previous, 'action_for_next_tick': action,
                           'planned_trajectories': plain(agent.pid_metadata), 'previous_controls': prior,
                           'navigation': {name: {'frame': snapshot.frame, 'values': value} for name, value in values.items()}}
                recorder.frame(CapturedFrame(snapshot.frame, snapshot.timestamp.elapsed_seconds,
                    obs['states']['expert'], [obs['states']['traffic']], [], context,
                    {name: (snapshot.frame, pixels[name]) for name in NAMES}))
                frames_processed += 1
                if emitted and snapshot.frame >= emitted[0]['frame'] + 40:
                    break
                if index == args.ticks:
                    break
                obs, pixels, values = navigation.step(client, world, actors, action, queues, nav_queues, six)
                CarlaDataProvider.on_carla_tick()
                coordinator.observe(action)
                previous = action
            coordinator.close(); coordinator = None
            recorder.close()
            dropped, budget_dropped, peak = recorder.dropped_frames, recorder.raw_budget_dropped_frames, recorder.peak_raw_bytes
            recorder = None
            with FeedbackStore(output / 'feedback_data') as store:
                triggers, anchors, windows = (store.list_ids(kind) for kind in ('trigger', 'anchor', 'event_window'))
                report.update(vad_frames=frames_processed, actual_criterion_events=len(criterion.events),
                    accepted_triggers=len(emitted), dropped_frames=dropped,
                    raw_budget_dropped_frames=budget_dropped, peak_raw_bytes=peak,
                    max_raw_bytes=128 * 1024 * 1024, model_checkpoint_sha256=digest(checkpoint),
                    config_sha256=digest(config), route_points=len(route_data), route_start_distance_m=route_distance)
                if not emitted:
                    if triggers or anchors or windows:
                        raise RuntimeError('unexpected records without a criterion trigger')
                    report['result'] = 'no criterion event observed'
                    (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
                    print(json.dumps(report, indent=2), flush=True)
                    return
                if len(triggers) != 1 or len(anchors) != 1 or len(windows) != 1:
                    raise RuntimeError('expected one trigger, anchor, and window')
                trigger, anchor, window = store.get(triggers[0]), store.get(anchors[0]), store.get(windows[0])
                if trigger.evidence.get('source') != 'OUTSIDE_ROUTE_LANES_INFRACTION':
                    raise RuntimeError('unexpected criterion event source')
                selection = trigger.metadata.get('simulator_checkpoint', {})
                if dropped or selection.get('status') != 'captured' or window.status != 'complete' or anchor.status != 'pending':
                    raise RuntimeError('incomplete or dropped source window: drops={}, selection={}, window={}, anchor={}'.format(
                        dropped, selection.get('status'), window.status, anchor.status))
                recipe = store.read_artifact(anchor.artifacts['simulator_checkpoint'])
                if hashlib.sha256(recipe).hexdigest() != selection['sha256']:
                    raise RuntimeError('saved checkpoint digest differs')
                frame_ids = window.frame_ids
                if anchor.frame_id not in frame_ids or len(frame_ids) - frame_ids.index(anchor.frame_id) - 1 < 60:
                    raise RuntimeError('window does not include a 60-tick continuation')
                anchor.artifacts['dense_route'] = store.put_artifact(json.dumps(route_data, allow_nan=False).encode(), 'application/json')
                anchor.metadata['lookback_seconds'] = selection['actual_before_seconds']
                store.save(anchor)
                report.update(anchor_id=anchor.id, trigger_id=trigger.id, window_id=window.id,
                    result='criterion event captured', event_source=trigger.evidence.get('source'),
                    selected_anchor_frame=selection['frame'], trigger_frame=store.get(trigger.frame_id).frame_number,
                    actual_lookback_seconds=selection['actual_before_seconds'], requested_lookback_seconds=1.,
                    checkpoint_interval_seconds=.5, history_frames=len(anchor.observation_history),
                    window_frames=len(frame_ids), dropped_frames=dropped, raw_budget_dropped_frames=budget_dropped,
                    max_raw_bytes=128 * 1024 * 1024, peak_raw_bytes=peak,
                    max_compressed_window_bytes=1536 * 1024 * 1024,
                    checkpoint_sha256=anchor.artifacts['simulator_checkpoint'].digest,
                    model_checkpoint_sha256=digest(checkpoint), config_sha256=digest(config),
                    route_points=len(route_data), route_start_distance_m=route_distance, anchor_replay_verified=False)
                (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
                print(json.dumps(report, indent=2), flush=True)
    except Exception as exc:
        report['failure'] = {'type': type(exc).__name__, 'message': str(exc)}
        (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
        raise
    finally:
        TrafficEvent.set_dict = original_set_dict
        if coordinator is not None:
            coordinator.close()
        if recorder is not None:
            recorder.close()
        if agent is not None and hasattr(agent, 'model'):
            agent.destroy()
        multi.stop_cameras(sensors)
        reactive.close(tm, actors, args.tm_port)
        client.get_world().apply_settings(initial)


if __name__ == '__main__':
    main()
