#!/usr/bin/env python3
"""Controlled feedback checkpoint with RGB, GNSS, IMU, speed and history.

This is not a VAD policy or Bench2Drive scenario. Both commands reload a
checkpoint-enabled dedicated CARLA server; the camera guard is experimental.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import uuid

ROOT = Path(__file__).resolve().parents[1]
CARLA_WORKSPACE = Path(os.environ.get('CARLA_CHECKPOINT_WORKSPACE', '/home/casko/phd-code/carla-casko'))
sys.path[:0] = [str(ROOT), str(CARLA_WORKSPACE / 'deterministic-cpt/checkpoint-workspace/scripts'),
                str(CARLA_WORKSPACE / 'deterministic-cpt/PythonAPI/examples')]
import carla
import numpy as np
import checkpoint_fixed_props as fixed_props
import checkpoint_multicamera_experiment as multi
import checkpoint_navigation_experiment as navigation
import checkpoint_rolling as rolling
import checkpoint_rolling_camera_experiment as camera
import checkpoint_scenario_bundle as common
import checkpoint_tm_prefix_reconstruction as reactive
from feedback_pipeline.carla_triggers import CarlaTriggerAdapter
from feedback_pipeline.carla_windows import state
from feedback_pipeline.checkpoint_events import CheckpointEvents
from feedback_pipeline.contracts import CollectionRun, Rerun, TrainingRound, Validation
from feedback_pipeline.multicamera_checkpoint_replay import load_multicamera_window
from feedback_pipeline.navigation_checkpoint_replay import load_navigation_frames, compare_navigation
from feedback_pipeline.store import FeedbackStore
from feedback_pipeline.window_recorder import AsyncWindowRecorder, CapturedFrame
from probe_feedback_checkpoint import SyntheticLaneEvent

NAMES = ('CAM_FRONT', 'CAM_FRONT_LEFT')
HISTORY = 10  # Matches the agent's previous-control cache length, not its model state.


def capture(client, tm_port, output):
    actors, tm, sensors, recorder, coordinator = {}, None, {}, None, None
    reactive.SameEpisodeTrafficCheckpoint = navigation.NavigationCheckpoint
    try:
        world, guard, specs, actors, tm = reactive.setup(client, 'Town01', tm_port, 17)
        configs = multi.camera_configs()
        nav_config = navigation.navigation_config()
        sensors, queues, nav_queues = navigation.start_sensors(world, actors, configs, nav_config)
        weather = common.get_weather(world)
        original_prepare = reactive.prepare_running_checkpoint
        def prepare_with_cameras(*args, **kwargs):
            recipe, slot = original_prepare(*args, **kwargs)
            recipe['experimental_cameras'] = json.loads(json.dumps(configs, allow_nan=False))
            recipe['experimental_navigation'] = json.loads(json.dumps(nav_config, allow_nan=False))
            return recipe, slot
        reactive.prepare_running_checkpoint = prepare_with_cameras
        backend = rolling.ReactivePrefixBuffer(world)
        recorder = AsyncWindowRecorder(output / 'feedback_data', TrainingRound('controlled-multicamera-round'),
            CollectionRun('controlled-multicamera-run', round_id='controlled-multicamera-round',
                          simulator={'map': 'Town01'}, seeds={'traffic_manager': 17}),
            before=7., after=5., max_bytes=256 * 1024 * 1024, queue_size=512)
        coordinator = CheckpointEvents(world, backend, {'client': client, 'traffic_manager': tm,
            'actors': actors, 'guard': guard, 'specs': specs, 'seed': 17, 'initial_weather': weather},
            recorder.trigger)
        adapter = CarlaTriggerAdapter(str(output / 'feedback_triggers.jsonl'))
        adapter.reset({'scenario': 'controlled-multicamera', 'synthetic_trigger': True})
        adapter.on_trigger = coordinator.trigger
        for index in range(260):
            action = {'brake': 1.0} if index < 160 else {'throttle': .4}
            observed, pixels, values = navigation.step(client, world, actors, action, queues, nav_queues)
            snap = world.get_snapshot()
            recorder.frame(CapturedFrame(snap.frame, snap.timestamp.elapsed_seconds,
                state(actors['expert']), [state(actors['traffic'])], [],
                {'applied_control': action, 'sampled_simulation': observed, 'synthetic_probe': True,
                 'navigation': {name: {'frame': snap.frame, 'values': value} for name, value in values.items()}},
                {name: (snap.frame, pixels[name]) for name in NAMES}))
            coordinator.observe(action)
            if index == 159:
                adapter.benchmark_event(SyntheticLaneEvent(), 'updated', snap.frame, snap.timestamp.elapsed_seconds)
        coordinator.close(); coordinator = None
        recorder.close(); recorder = None
        with FeedbackStore(output / 'feedback_data') as store:
            ids = store.list_ids('anchor')
            if len(ids) != 1:
                raise RuntimeError('expected one checkpoint anchor')
            anchor, frames, recipe, images, _, _ = load_multicamera_window(store, ids[0], NAMES, HISTORY)
            reactive.validate_recipe(recipe, allow_experimental_camera=True)
            multi.validate_camera_configs(recipe.get('experimental_cameras'))
            navigation.validate_navigation_config(recipe.get('experimental_navigation'))
            load_navigation_frames(frames)
            report = {'scope': 'controlled Town01; synthetic trigger; two RGB cameras, GNSS, IMU and speed',
                      'anchor_id': anchor.id, 'history_frames': HISTORY, 'camera_names': list(NAMES),
                      'checkpoint_frame': frames[HISTORY].frame_number,
                      'checkpoint_sha256': anchor.artifacts['simulator_checkpoint'].digest,
                      'frames_per_camera': len(frames), 'navigation_frames': len(frames), 'replay_verified': False}
        (output / 'capture_report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
        return report
    finally:
        if coordinator is not None:
            coordinator.close()
        if recorder is not None:
            recorder.close()
        multi.stop_cameras(sensors)
        reactive.close(tm, actors, tm_port)


def replay(client, tm_port, output, data_root, anchor_id, loaded):
    anchor, frames, recipe, source_images, source_samples, actions = loaded
    source_navigation = load_navigation_frames(frames)
    actors, tm, sensors = {}, None, {}
    report = {'scope': 'controlled two-camera, GNSS, IMU and speed scenario; no policy or ScenarioRunner',
              'anchor_id': anchor.id, 'checkpoint_sha256': anchor.artifacts['simulator_checkpoint'].digest,
              'history_frames': HISTORY, 'sensor_internal_state_checkpointed': False,
              'policy_state_checkpointed': False, 'failure': None}
    try:
        world, guard, specs, actors, tm = reactive.setup(client, recipe['map'], tm_port, recipe['tm_seed'],
            recipe['actors'], recipe['initial_weather'], recipe.get('tm_config'))
        if fixed_props.canonical(guard['records']) != recipe['fixed_props']:
            raise RuntimeError('fixed props differ')
        sensors, queues, nav_queues = navigation.start_sensors(world, actors, recipe['experimental_cameras'],
                                                             recipe['experimental_navigation'])
        prefix = [navigation.step(client, world, actors, action, queues, nav_queues) for action in recipe['prefix']]
        if len(prefix) < HISTORY + 1:
            raise RuntimeError('prefix does not contain the required history')
        slot = navigation.NavigationCheckpoint(client, world, tm, actors, guard)
        slot.capture()
        if reactive.boundary(world, actors, reactive.traffic_labels(specs)) != recipe['boundary']:
            raise RuntimeError('reconstructed checkpoint boundary differs')
        result = prefix[-(HISTORY + 1):]
        result.extend(navigation.step(client, world, actors, action, queues, nav_queues) for action in actions)
        if len(result) != len(frames):
            raise RuntimeError('reconstructed history and window length differs')
        first = next(({'frame_offset': index - HISTORY, **difference}
                      for index, (a, (b, _, _)) in enumerate(zip(source_samples, result))
                      if (difference := camera.first_difference(a, b)) is not None), None)
        rgb = {}
        for name in NAMES:
            errors = [float(np.abs(a.astype(np.int16) - pixels[name].astype(np.int16)).mean())
                      for a, (_, pixels, _) in zip(source_images[name], result)]
            rgb[name] = {'exact_frames': int(sum(np.array_equal(a, pixels[name])
                             for a, (_, pixels, _) in zip(source_images[name], result))),
                         'mean_absolute_error_0_255': sum(errors) / len(errors),
                         'max_frame_mean_absolute_error_0_255': max(errors)}
            base = name.lower()
            camera.write_video(output / (base + '_original.mp4'), source_images[name], 'ORIGINAL')
            camera.write_video(output / (base + '_reconstructed.mp4'),
                               [pixels[name] for _, pixels, _ in result], 'RECONSTRUCTED')
            subprocess.run(['ffmpeg', '-v', 'error', '-n', '-i', str(output / (base + '_original.mp4')),
                '-i', str(output / (base + '_reconstructed.mp4')), '-filter_complex', 'hstack=inputs=2',
                '-c:v', 'libx264', '-crf', '18', '-pix_fmt', 'yuv420p',
                str(output / (base + '_side_by_side.mp4'))], check=True)
        nav_comparison = compare_navigation(source_navigation, [values for _, _, values in result])
        report.update(boundary_exact=True, frame_count=len(result), first_state_difference=first,
                      exact_recorded_state_match=first is None, navigation=nav_comparison, rgb=rgb)
        accepted = first is None and nav_comparison['accepted']
        if not accepted:
            report['failure'] = {'type': 'RuntimeError', 'message': 'sampled simulation or navigation differs'}
        (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
        with FeedbackStore(data_root) as store:
            current = store.get(anchor_id)
            if current.artifacts['simulator_checkpoint'].digest != report['checkpoint_sha256']:
                raise RuntimeError('checkpoint changed during replay')
            validation = Validation(status='accepted' if accepted else 'rejected',
                reasons=[] if accepted else ['sampled simulation or navigation differs'], metrics={
                    'frame_count': len(result), 'history_frames': HISTORY,
                    'first_state_difference': first, 'navigation': nav_comparison, 'rgb': rgb})
            rerun = Rerun(uuid.uuid4().hex, anchor_id=anchor_id, status='complete' if accepted else 'failed',
                reason=None if accepted else 'sampled simulation or navigation differs', state_match=validation,
                simulator={'map': recipe['map'], 'scope': report['scope']},
                metadata={'limitations': ['no policy inference', 'model state not restored',
                                          'sensor internals not checkpointed', 'RGB equality not required']},
                artifacts={'report': store.put_artifact((output / 'report.json').read_bytes(), 'application/json')})
            current.metadata['replay_verified'] = accepted
            current.metadata['replay_verification_scope'] = report['scope']
            store.save(current, rerun)
        if not accepted:
            raise RuntimeError('sampled simulation or navigation differs')
        return report
    except Exception as exc:
        report['failure'] = {'type': type(exc).__name__, 'message': str(exc)}
        (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
        raise
    finally:
        multi.stop_cameras(sensors)
        reactive.close(tm, actors, tm_port)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('operation', choices=('capture', 'replay'))
    p.add_argument('--port', type=int, required=True)
    p.add_argument('--tm-port', type=int, required=True)
    p.add_argument('--output', required=True)
    p.add_argument('--feedback-data')
    p.add_argument('--anchor')
    args = p.parse_args()
    if args.operation == 'replay' and (not args.feedback_data or not args.anchor):
        p.error('replay requires --feedback-data and --anchor')
    if args.operation == 'capture' and (args.feedback_data or args.anchor):
        p.error('capture does not use --feedback-data or --anchor')
    loaded = None
    if args.operation == 'replay':
        with FeedbackStore(args.feedback_data) as store:
            loaded = load_multicamera_window(store, args.anchor, NAMES, HISTORY)
        reactive.validate_recipe(loaded[2], allow_experimental_camera=True)
        multi.validate_camera_configs(loaded[2].get('experimental_cameras'))
        navigation.validate_navigation_config(loaded[2].get('experimental_navigation'))
        load_navigation_frames(loaded[1])
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    original = client.get_world().get_settings()
    try:
        result = (capture(client, args.tm_port, output) if args.operation == 'capture' else
                  replay(client, args.tm_port, output, args.feedback_data, args.anchor, loaded))
        print(json.dumps(result, indent=2), flush=True)
    finally:
        client.get_world().apply_settings(original)


if __name__ == '__main__':
    main()
