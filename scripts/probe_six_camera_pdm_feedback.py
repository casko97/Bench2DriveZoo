#!/usr/bin/env python3
"""Controlled six-camera feedback source and PDM-Lite continuation.

Uses scripted source controls and a synthetic route. This is neither a VAD
rollout nor a Bench2Drive scenario. Run on a dedicated checkpoint server.
"""
import argparse
import json
import os
from pathlib import Path
import random
import subprocess
import uuid

from probe_pdm_checkpoint_takeover import (GARAGE, EXPECTED_REVISION, control_dict, file_digest,
                                            route_for_ego, carla, np, AutoPilot, CarlaDataProvider,
                                            PdmLiteAdapter, fixed_props, navigation, reactive, multi)
import cv2
import checkpoint_six_camera_experiment as six
from feedback_pipeline.contracts import (Anchor, CollectionRun, Correction, EventWindow, Frame,
                                         Rerun, TrainingRound, Trigger, Validation)
from feedback_pipeline.expert_observations import ExpertObservationWriter
from feedback_pipeline.store import FeedbackStore

NAMES = tuple(spec['id'] for spec in six.camera_configs())


def store_source_frame(store, run_id, snapshot, observed, pixels, values, action):
    artifacts = {}
    if set(pixels) != set(NAMES):
        raise RuntimeError('source camera set differs')
    for name in NAMES:
        image = pixels[name]
        if image.shape != (900, 1600, 3) or image.dtype != np.uint8:
            raise RuntimeError('invalid source camera dimensions')
        success, encoded = cv2.imencode('.png', image)
        if not success:
            raise RuntimeError('source camera encoding failed')
        artifacts[name] = store.put_artifact(encoded.tobytes(), 'image/png')
    number = snapshot.frame
    frame = Frame('{}:{}'.format(run_id, number), run_id=run_id, frame_number=number,
        simulation_time_seconds=snapshot.timestamp.elapsed_seconds,
        coordinate_frames={'states': 'CARLA world'}, ego_state=observed['states']['expert'],
        actor_states=[observed['states']['traffic']],
        policy_context={'sampled_simulation': observed, 'applied_control': action,
                        'navigation': {name: {'frame': number, 'values': value} for name, value in values.items()}},
        metadata={'sensor_frames': {name: number for name in NAMES}, 'synthetic_source': True},
        artifacts=artifacts)
    store.save(frame)
    return frame


def render_comparison(store, source_frames, correction, manifest, output, *, history_frames=(), trigger_frame=None, source_label='SOURCE', trigger_label='SYNTHETIC TRIGGER'):
    # Decode one pair of six-camera observations at a time.
    if len(source_frames) != len(manifest['frames']) or not source_frames:
        raise ValueError('source and expert observation counts differ')
    output = Path(output)
    raw_output = output.with_name(output.stem + '.mpeg4.tmp.mp4')
    if output.exists() or raw_output.exists():
        raise FileExistsError('comparison video output already exists')
    writer = cv2.VideoWriter(str(raw_output), cv2.VideoWriter_fourcc(*'mp4v'), 20, (1920, 360))
    if not writer.isOpened():
        raise RuntimeError('could not create comparison video')
    anchor_time = source_frames[0].simulation_time_seconds
    sequence = [(frame, None) for frame in history_frames] + list(zip(source_frames, manifest['frames']))
    try:
        for source, row in sequence:
            pairs = []
            for name in NAMES:
                source_image = cv2.imdecode(np.frombuffer(store.read_artifact(source.artifacts[name]),
                                                           dtype=np.uint8), cv2.IMREAD_COLOR)
                if source_image is None or source_image.shape != (900, 1600, 3):
                    raise RuntimeError('stored source camera image is invalid')
                source_image = cv2.resize(source_image, (320, 180), interpolation=cv2.INTER_AREA)
                cv2.rectangle(source_image, (0, 0), (319, 23), (0, 0, 0), -1)
                cv2.putText(source_image, name + ' ' + source.policy_context.get('display_label', source_label), (4, 16), cv2.FONT_HERSHEY_SIMPLEX, .39, (255, 255, 255), 1)
                if row is None:
                    expert_image = np.zeros((180, 320, 3), dtype=np.uint8)
                    cv2.putText(expert_image, 'PDM starts at anchor', (20, 92), cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 255, 255), 1)
                else:
                    artifact = correction.artifacts[row['camera_artifacts'][name]]
                    expert_image = cv2.imdecode(np.frombuffer(store.read_artifact(artifact), dtype=np.uint8), cv2.IMREAD_COLOR)
                    if expert_image is None or expert_image.shape != (900, 1600, 3):
                        raise RuntimeError('stored expert camera image is invalid')
                    expert_image = cv2.resize(expert_image, (320, 180), interpolation=cv2.INTER_AREA)
                    cv2.rectangle(expert_image, (0, 0), (319, 23), (0, 0, 0), -1)
                    cv2.putText(expert_image, name + ' PDM-LITE', (4, 16), cv2.FONT_HERSHEY_SIMPLEX, .39, (255, 255, 255), 1)
                pairs.append(np.hstack((source_image, expert_image)))
            canvas = np.vstack((np.hstack(pairs[:3]), np.hstack(pairs[3:])))
            time_label = 'Time from anchor: {:+.2f} s'.format(source.simulation_time_seconds - anchor_time)
            if trigger_frame is not None and source.frame_number >= trigger_frame:
                time_label += ' | ' + trigger_label if source.frame_number == trigger_frame else ' | AFTER ' + trigger_label
            cv2.rectangle(canvas, (0, 337), (470, 359), (0, 0, 0), -1)
            cv2.putText(canvas, time_label, (4, 353), cv2.FONT_HERSHEY_SIMPLEX, .42, (255, 255, 255), 1)
            writer.write(canvas)
    finally:
        writer.release()
    # OpenCV's mp4v is MPEG-4 Part 2, which many browsers cannot play.
    subprocess.run(['ffmpeg', '-hide_banner', '-loglevel', 'error', '-n', '-i', str(raw_output),
                    '-c:v', 'libx264', '-preset', 'medium', '-crf', '18',
                    '-pix_fmt', 'yuv420p', '-movflags', '+faststart', '-an', str(output)], check=True)
    raw_output.unlink()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', required=True)
    p.add_argument('--port', type=int, required=True)
    p.add_argument('--tm-port', type=int, required=True)
    p.add_argument('--ticks', type=int, default=20)
    args = p.parse_args()
    if not 1 <= args.ticks <= 100:
        p.error('--ticks must be between 1 and 100')
    revision = subprocess.check_output(['git', '-C', str(GARAGE), 'rev-parse', 'HEAD'], text=True).strip()
    if revision != EXPECTED_REVISION or subprocess.check_output(
            ['git', '-C', str(GARAGE), 'status', '--porcelain', '--untracked-files=no'], text=True).strip():
        raise RuntimeError('Garage revision or tracked files differ from the validated expert')
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    os.chdir(str(GARAGE))
    os.environ['DATAGEN'] = '0'
    os.environ['DEBUG_CHALLENGE'] = '0'
    os.environ.pop('SAVE_PATH', None)
    random.seed(0)
    np.random.seed(0)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    initial = client.get_world().get_settings()
    actors, sensors, tm, adapter = {}, {}, None, None
    old_hero = CarlaDataProvider.get_hero_actor
    result = {'scope': 'controlled scripted source and synthetic route; not VAD or Bench2Drive',
              'ticks': args.ticks, 'training_ready': False, 'failure': None,
              'limitations': ['no VAD or ScenarioRunner state', 'synthetic trigger and route',
                              'prefix reconstruction, not a native sensor snapshot',
                              'correction not validated for training or safety']}
    try:
        with FeedbackStore(output / 'feedback_data') as store:
            run_id, round_id = uuid.uuid4().hex, uuid.uuid4().hex
            store.save(TrainingRound(round_id, configuration={'scope': result['scope']}),
                       CollectionRun(run_id, round_id=round_id, simulator={'map': 'Town01'},
                                     seeds={'traffic_manager': 17}, scenario={'synthetic': True}))
            print('Capturing controlled six-camera source', flush=True)
            world, guard, specs, actors, tm = reactive.setup(client, 'Town01', args.tm_port, 17)
            configs, nav_config = six.camera_configs(), navigation.navigation_config()
            sensors, queues, nav_queues = navigation.start_sensors(world, actors, configs, nav_config, six)
            weather = common.get_weather(world)
            prefix = [{'brake': 1.0} for _ in range(8)]
            for action in prefix:
                obs, pixels, values = navigation.step(client, world, actors, action, queues, nav_queues, six)
            reactive.SameEpisodeTrafficCheckpoint = navigation.NavigationCheckpoint
            recipe, _ = reactive.prepare_running_checkpoint(client, world, tm, actors, guard, specs, 17, prefix, weather)
            recipe['experimental_cameras'], recipe['experimental_navigation'] = configs, nav_config
            anchor_snapshot = world.get_snapshot()
            source_frames = [store_source_frame(store, run_id, anchor_snapshot, obs, pixels, values, prefix[-1])]
            for _ in range(args.ticks):
                action = {'throttle': 0.4}
                obs, pixels, values = navigation.step(client, world, actors, action, queues, nav_queues, six)
                source_frames.append(store_source_frame(store, run_id, world.get_snapshot(), obs, pixels, values, action))
            if any(b.frame_number != a.frame_number + 1 or
                   b.simulation_time_seconds <= a.simulation_time_seconds
                   for a, b in zip(source_frames, source_frames[1:])):
                raise RuntimeError('source observation timeline is not consecutive')
            trigger = Trigger(uuid.uuid4().hex, run_id=run_id, frame_id=source_frames[0].id,
                              trigger_type='synthetic', evidence={'scope': result['scope']})
            anchor = Anchor(uuid.uuid4().hex, trigger_id=trigger.id, frame_id=source_frames[0].id,
                            metadata={'replay_verified': False, 'lookback_seconds': 0.0},
                            artifacts={'simulator_checkpoint': store.put_artifact(
                                json.dumps(recipe, allow_nan=False).encode('utf-8'), 'application/json')})
            window = EventWindow(uuid.uuid4().hex, trigger_id=trigger.id, status='complete',
                                 frame_ids=[frame.id for frame in source_frames],
                                 actual_after_seconds=source_frames[-1].simulation_time_seconds-source_frames[0].simulation_time_seconds,
                                 requested_after_seconds=args.ticks * 0.05)
            store.save(trigger, anchor, window)
            result.update(anchor_id=anchor.id, checkpoint_sha256=anchor.artifacts['simulator_checkpoint'].digest,
                          source_frames=len(source_frames))
            multi.stop_cameras(sensors); sensors = {}
            reactive.close(tm, actors, args.tm_port); actors, tm = {}, None
            print('Reconstructing checkpoint for PDM-Lite', flush=True)
            world, guard, specs, actors, tm = reactive.setup(client, recipe['map'], args.tm_port, recipe['tm_seed'],
                recipe['actors'], recipe['initial_weather'], recipe.get('tm_config'))
            if fixed_props.canonical(guard['records']) != recipe['fixed_props']:
                raise RuntimeError('fixed props differ')
            sensors, queues, nav_queues = navigation.start_sensors(world, actors, configs, nav_config, six)
            for action in prefix:
                obs, pixels, values = navigation.step(client, world, actors, action, queues, nav_queues, six)
            slot = navigation.NavigationCheckpoint(client, world, tm, actors, guard)
            slot.capture()
            if reactive.boundary(world, actors, reactive.traffic_labels(specs)) != recipe['boundary']:
                raise RuntimeError('reconstructed checkpoint boundary differs')
            from checkpoint_rolling_same_control_probe import first_difference
            if first_difference(source_frames[0].policy_context['sampled_simulation'], obs) is not None:
                raise RuntimeError('anchor sampled state differs')
            source_nav = source_frames[0].policy_context['navigation']
            if any(source_nav[name]['values'] != values[name] for name in values):
                raise RuntimeError('anchor navigation differs')
            result['boundary_exact'] = True
            snap = world.get_snapshot()
            CarlaDataProvider.set_client(client)
            CarlaDataProvider.set_world(world)
            for actor in actors.values():
                CarlaDataProvider.register_actor(actor)
            CarlaDataProvider.on_carla_tick()
            CarlaDataProvider.get_hero_actor = staticmethod(lambda: actors['expert'])
            gps, route = route_for_ego(world, actors['expert'])
            adapter = PdmLiteAdapter(AutoPilot, CarlaDataProvider, config_path='', route_index=0,
                world=world, ego=actors['expert'], gps_route=gps, world_route=route,
                scenario_state=[], provenance={'revision': revision}, traffic_manager=tm)
            if world.get_snapshot().frame != snap.frame:
                raise RuntimeError('world advanced during expert initialization')
            route_data = [{'location': {'x': transform.location.x, 'y': transform.location.y, 'z': transform.location.z},
                           'rotation': {'pitch': transform.rotation.pitch, 'yaw': transform.rotation.yaw, 'roll': transform.rotation.roll},
                           'road_option': int(option.value)} for transform, option in route]
            route_bytes = json.dumps(route_data, allow_nan=False).encode('utf-8')
            writer = ExpertObservationWriter(store, list(NAMES), args.ticks + 1)
            def append(index, applied):
                current = world.get_snapshot()
                writer.append({'offset': index, 'source_frame': source_frames[index].frame_number,
                    'replay_frame': current.frame, 'simulation_time_seconds': current.timestamp.elapsed_seconds,
                    'state': obs, 'navigation': values, 'control_applied': applied}, pixels)
            append(0, None)
            start = actors['expert'].get_location()
            for index in range(1, args.ticks + 1):
                snap = world.get_snapshot()
                control = adapter.run_step({'imu': (snap.frame, values['IMU'])}, snap.timestamp.elapsed_seconds)
                if world.get_snapshot().frame != snap.frame:
                    raise RuntimeError('world advanced while expert computed control')
                command = control_dict(control)
                obs, pixels, values = navigation.step(client, world, actors, command, queues, nav_queues, six)
                CarlaDataProvider.on_carla_tick()
                append(index, command)
            artifacts, manifest = writer.finish()
            result['ego_displacement_m'] = start.distance(actors['expert'].get_location())
            result['expert_file_sha256'] = {name: file_digest(GARAGE / name) for name in
                ('team_code/autopilot.py', 'team_code/config.py', 'team_code/speed_limits/Town01_speed_limits.npy')}
            rerun = Rerun(uuid.uuid4().hex, anchor_id=anchor.id, status='pending',
                state_match=Validation(status='accepted', metrics={'boundary_exact': True, 'anchor_state_exact': True,
                                                                    'anchor_navigation_exact': True}),
                simulator={'map': 'Town01', 'scope': result['scope']}, seeds={'traffic_manager': 17},
                metadata={'limitations': result['limitations'], 'expert': adapter.provenance},
                artifacts={'route': store.put_artifact(route_bytes, 'application/json')})
            correction = Correction(uuid.uuid4().hex, rerun_id=rerun.id, status='pending',
                provider={'name': 'PDM-Lite', **adapter.provenance},
                coordinate_frames={'states': 'CARLA world', 'controls': 'CARLA vehicle control'},
                validation=Validation(status='pending'), metadata={'training_ready': False, 'observation_frames': len(manifest['frames'])},
                artifacts=artifacts)
            anchor.metadata['replay_verified'] = True
            anchor.metadata['replay_verification_scope'] = 'controlled anchor boundary, sampled state and navigation only'
            store.save(anchor, rerun, correction)
            result.update(rerun_id=rerun.id, correction_id=correction.id, observation_frames=len(manifest['frames']),
                          camera_images=len(NAMES)*len(manifest['frames']), camera_size=[1600, 900],
                          expert_revision=revision, buffer='one six-camera observation plus bounded metadata')
            (output / 'observation_manifest.json').write_bytes(store.read_artifact(artifacts['observation_manifest']))
            render_comparison(store, source_frames, correction, manifest, output / 'six_camera_source_pdm.mp4')
            (output / 'report.json').write_text(json.dumps(result, indent=2, allow_nan=False))
            print(json.dumps(result, indent=2), flush=True)
    except Exception as exc:
        result['failure'] = {'type': type(exc).__name__, 'message': str(exc)}
        (output / 'report.json').write_text(json.dumps(result, indent=2, allow_nan=False))
        raise
    finally:
        if adapter is not None:
            adapter.close()
        CarlaDataProvider.get_hero_actor = old_hero
        multi.stop_cameras(sensors)
        reactive.close(tm, actors, args.tm_port)
        client.get_world().apply_settings(initial)


if __name__ == '__main__':
    main()
