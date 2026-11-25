#!/usr/bin/env python3
"""Capture or replay a controlled camera checkpoint through the feedback store.

Experimental Town01 scenario and synthetic trigger, not Bench2Drive or policy
inference. Both commands modify a dedicated checkpoint-enabled CARLA server.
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
import checkpoint_rolling as rolling
import checkpoint_rolling_camera_experiment as camera
import checkpoint_scenario_bundle as common
import checkpoint_tm_prefix_reconstruction as reactive
from feedback_pipeline.camera_checkpoint_replay import load_camera_window
from feedback_pipeline.carla_triggers import CarlaTriggerAdapter
from feedback_pipeline.carla_windows import state
from feedback_pipeline.checkpoint_events import CheckpointEvents
from feedback_pipeline.contracts import CollectionRun, Rerun, TrainingRound, Validation
from feedback_pipeline.store import FeedbackStore
from feedback_pipeline.window_recorder import AsyncWindowRecorder, CapturedFrame
from probe_feedback_checkpoint import SyntheticLaneEvent


def config():
    return {'schema': 'experimental-rgb-camera-v1', 'blueprint': 'sensor.camera.rgb',
            'attachment': 'expert', 'transform': {'x': 1.5, 'y': 0., 'z': 1.6,
            'pitch': 0., 'yaw': 0., 'roll': 0.}, 'image_size_x': 640,
            'image_size_y': 360, 'fov': 80, 'sensor_tick': 0.}


def capture(client, tm_port, output):
    actors, tm, sensor, recorder, coordinator = {}, None, None, None, None
    reactive.SameEpisodeTrafficCheckpoint = camera.PassiveCameraExperiment
    try:
        world, guard, specs, actors, tm = reactive.setup(client, 'Town01', tm_port, 17)
        cfg = config()
        sensor, images = camera.start_camera_from_config(world, actors, cfg)
        weather = common.get_weather(world)
        original_prepare = reactive.prepare_running_checkpoint
        def prepare_with_camera(*args, **kwargs):
            recipe, slot = original_prepare(*args, **kwargs)
            recipe['experimental_camera'] = json.loads(json.dumps(cfg, allow_nan=False))
            return recipe, slot
        reactive.prepare_running_checkpoint = prepare_with_camera
        backend = rolling.ReactivePrefixBuffer(world)
        recorder = AsyncWindowRecorder(output / 'feedback_data', TrainingRound('controlled-camera-round'),
            CollectionRun('controlled-camera-run', round_id='controlled-camera-round',
                          simulator={'map': 'Town01'}, seeds={'traffic_manager': 17}),
            before=7., after=5., max_bytes=256 * 1024 * 1024, queue_size=512)
        coordinator = CheckpointEvents(world, backend, {'client': client, 'traffic_manager': tm,
            'actors': actors, 'guard': guard, 'specs': specs, 'seed': 17, 'initial_weather': weather},
            recorder.trigger)
        adapter = CarlaTriggerAdapter(str(output / 'feedback_triggers.jsonl'))
        adapter.reset({'scenario': 'controlled-camera', 'synthetic_trigger': True})
        adapter.on_trigger = coordinator.trigger
        for index in range(260):
            action = {'brake': 1.0} if index < 160 else {'throttle': .4}
            observed, pixels = camera.tick_image(client, world, actors, action, images)
            snap = world.get_snapshot()
            recorder.frame(CapturedFrame(snap.frame, snap.timestamp.elapsed_seconds,
                state(actors['expert']), [state(actors['traffic'])], [],
                {'applied_control': action, 'sampled_simulation': observed, 'synthetic_probe': True},
                {'CAM_FRONT': (snap.frame, pixels)}))
            coordinator.observe(action)
            if index == 159:
                adapter.benchmark_event(SyntheticLaneEvent(), 'updated', snap.frame, snap.timestamp.elapsed_seconds)
        coordinator.close(); coordinator = None
        recorder.close(); recorder = None
        with FeedbackStore(output / 'feedback_data') as store:
            ids = store.list_ids('anchor')
            if len(ids) != 1:
                raise RuntimeError('expected one camera checkpoint anchor')
            anchor, frames, recipe, images, _, _ = load_camera_window(store, ids[0])
            reactive.validate_recipe(recipe, allow_experimental_camera=True)
            camera.validate_camera_config(recipe.get('experimental_camera'))
            report = {'scope': 'controlled Town01; synthetic trigger, ego RGB, no policy or ScenarioRunner',
                      'anchor_id': anchor.id, 'checkpoint_frame': frames[0].frame_number,
                      'checkpoint_sha256': anchor.artifacts['simulator_checkpoint'].digest,
                      'frame_count': len(frames), 'camera_frames': len(images),
                      'replay_verified': False}
        (output / 'capture_report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
        return report
    finally:
        if coordinator is not None:
            coordinator.close()
        if recorder is not None:
            recorder.close()
        if sensor is not None:
            sensor.stop(); sensor.destroy()
        reactive.close(tm, actors, tm_port)


def replay(client, tm_port, output, data_root, anchor_id, loaded):
    anchor, frames, recipe, source_images, source_samples, actions = loaded
    actors, tm, sensor = {}, None, None
    report = {'scope': 'controlled ego RGB and reactive TM; synthetic event, no policy or ScenarioRunner',
              'anchor_id': anchor.id, 'checkpoint_sha256': anchor.artifacts['simulator_checkpoint'].digest,
              'sensor_internal_state_checkpointed': False, 'policy_state_checkpointed': False,
              'failure': None}
    try:
        world, guard, specs, actors, tm = reactive.setup(client, recipe['map'], tm_port, recipe['tm_seed'],
            recipe['actors'], recipe['initial_weather'], recipe.get('tm_config'))
        if fixed_props.canonical(guard['records']) != recipe['fixed_props']:
            raise RuntimeError('fixed props differ')
        sensor, images = camera.start_camera_from_config(world, actors, recipe['experimental_camera'])
        boundary_observation, boundary_image = None, None
        for action in recipe['prefix']:
            boundary_observation, boundary_image = camera.tick_image(client, world, actors, action, images)
        slot = camera.PassiveCameraExperiment(client, world, tm, actors, guard)
        slot.capture()
        if reactive.boundary(world, actors, reactive.traffic_labels(specs)) != recipe['boundary']:
            raise RuntimeError('reconstructed checkpoint boundary differs')
        result = [(boundary_observation, boundary_image)]
        result.extend(camera.tick_image(client, world, actors, action, images) for action in actions)
        first = next(({'frame_offset': index, **difference} for index, (a, (b, _))
                      in enumerate(zip(source_samples, result))
                      if (difference := camera.first_difference(a, b)) is not None), None)
        errors = [float(np.abs(a.astype(np.int16) - b.astype(np.int16)).mean())
                  for a, (_, b) in zip(source_images, result)]
        report.update(boundary_exact=True, frame_count=len(result), first_state_difference=first,
            exact_recorded_state_match=first is None,
            exact_rgb_frames=int(sum(np.array_equal(a, b) for a, (_, b) in zip(source_images, result))),
            rgb_mean_absolute_error_0_255=sum(errors) / len(errors),
            rgb_max_frame_mean_absolute_error_0_255=max(errors))
        if first is not None:
            report['failure'] = {'type': 'RuntimeError', 'message': 'sampled simulation state differs'}
        camera.write_video(output / 'original.mp4', source_images, 'ORIGINAL')
        camera.write_video(output / 'reconstructed.mp4', [image for _, image in result], 'RECONSTRUCTED')
        subprocess.run(['ffmpeg', '-v', 'error', '-n', '-i', str(output / 'original.mp4'),
            '-i', str(output / 'reconstructed.mp4'), '-filter_complex', 'hstack=inputs=2',
            '-c:v', 'libx264', '-crf', '18', '-pix_fmt', 'yuv420p', str(output / 'side_by_side.mp4')], check=True)
        (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
        accepted = first is None
        with FeedbackStore(data_root) as store:
            current = store.get(anchor_id)
            if current.artifacts['simulator_checkpoint'].digest != report['checkpoint_sha256']:
                raise RuntimeError('checkpoint changed during replay')
            validation = Validation(status='accepted' if accepted else 'rejected',
                reasons=[] if accepted else ['sampled simulation state differs'], metrics={
                    'frame_count': len(result), 'first_state_difference': first,
                    'rgb_mean_absolute_error_0_255': report['rgb_mean_absolute_error_0_255']})
            rerun = Rerun(uuid.uuid4().hex, anchor_id=anchor_id, status='complete' if accepted else 'failed',
                reason=None if accepted else 'sampled simulation state differs', state_match=validation,
                simulator={'map': recipe['map'], 'scope': report['scope']},
                metadata={'limitations': ['no policy inference', 'sensor internals not checkpointed',
                                          'RGB pixels are compared but not required to match']},
                artifacts={'report': store.put_artifact((output / 'report.json').read_bytes(), 'application/json')})
            current.metadata['replay_verified'] = accepted
            current.metadata['replay_verification_scope'] = report['scope']
            store.save(current, rerun)
        if not accepted:
            raise RuntimeError('sampled simulation state differs')
        return report
    except Exception as exc:
        report['failure'] = {'type': type(exc).__name__, 'message': str(exc)}
        (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
        raise
    finally:
        if sensor is not None:
            sensor.stop(); sensor.destroy()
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
            loaded = load_camera_window(store, args.anchor)
        reactive.validate_recipe(loaded[2], allow_experimental_camera=True)
        camera.validate_camera_config(loaded[2].get('experimental_camera'))
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    original = client.get_world().get_settings()
    try:
        report = (capture(client, args.tm_port, output) if args.operation == 'capture' else
                  replay(client, args.tm_port, output, args.feedback_data, args.anchor, loaded))
        print(json.dumps(report, indent=2), flush=True)
    finally:
        client.get_world().apply_settings(original)


if __name__ == '__main__':
    main()
