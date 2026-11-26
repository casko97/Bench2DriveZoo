#!/usr/bin/env python3
"""Run isolated PDM-Lite from a verified controlled VAD-source checkpoint.

The source was real VAD inference in a restricted scene, but its trigger and
route are synthetic and no Bench2Drive ScenarioRunner state is restored.
"""
import argparse
import json
import os
from pathlib import Path
import random
import subprocess
import uuid

from probe_pdm_checkpoint_takeover import (GARAGE, EXPECTED_REVISION, control_dict, file_digest,
    carla, np, AutoPilot, CarlaDataProvider, PdmLiteAdapter, fixed_props, navigation, reactive, multi)
from probe_six_camera_pdm_feedback import NAMES, render_comparison
import checkpoint_six_camera_experiment as six
from checkpoint_rolling_same_control_probe import first_difference
from agents.navigation.local_planner import RoadOption
from feedback_pipeline.controlled_route import deserialize_dense_route
from feedback_pipeline.contracts import Correction, Rerun, Validation
from feedback_pipeline.continuation_comparison import compare_continuations
from feedback_pipeline.expert_observations import ExpertObservationWriter
from feedback_pipeline.store import FeedbackStore
from feedback_pipeline.vad_checkpoint_source import load_vad_source


def make_transform(location, rotation):
    return carla.Transform(carla.Location(**location), carla.Rotation(**rotation))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--feedback-data', required=True)
    p.add_argument('--anchor', required=True)
    p.add_argument('--port', required=True, type=int)
    p.add_argument('--tm-port', required=True, type=int)
    p.add_argument('--output', required=True)
    p.add_argument('--ticks', type=int, default=10)
    p.add_argument('--allow-mixed-source', action='store_true',
                   help='allow the controlled VAD-control replay followed by manual override')
    args = p.parse_args()
    if not 1 <= args.ticks <= 100:
        p.error('--ticks must be between 1 and 100')
    revision = subprocess.check_output(['git', '-C', str(GARAGE), 'rev-parse', 'HEAD'], text=True).strip()
    if revision != EXPECTED_REVISION or subprocess.check_output(
            ['git', '-C', str(GARAGE), 'status', '--porcelain', '--untracked-files=no'], text=True).strip():
        raise RuntimeError('Garage revision or tracked files differ from the validated expert')
    with FeedbackStore(args.feedback_data) as store:
        anchor, trigger, training, history_frames, source_frames, recipe, route_data = load_vad_source(store, args.anchor, args.ticks, NAMES, allow_mixed_source=args.allow_mixed_source)
    reactive.validate_recipe(recipe, allow_experimental_camera=True)
    six.validate_camera_configs(recipe.get('experimental_cameras'))
    navigation.validate_navigation_config(recipe.get('experimental_navigation'))
    gps, route = deserialize_dense_route(route_data, make_transform, RoadOption)
    if len(route) < 20:
        raise ValueError('source route is too short for PDM-Lite')
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    os.chdir(str(GARAGE))
    os.environ['DATAGEN'] = '0'
    os.environ['DEBUG_CHALLENGE'] = '0'
    os.environ.pop('SAVE_PATH', None)
    random.seed(0)
    np.random.seed(0)
    mixed = training.configuration.get('source_mode') == 'vad_replay_then_manual'
    real_criterion = training.configuration.get('source_mode') == 'vad_standalone_lane_criterion'
    scope = ('controlled VAD-control replay and manual override, with PDM-Lite continuation' if mixed else
             'controlled VAD source with standalone lane criterion and PDM-Lite continuation' if real_criterion else
             'controlled VAD source and PDM-Lite continuation, synthetic route and trigger')
    report = {'scope': scope,
              'anchor_id': args.anchor, 'source_trigger_id': trigger.id, 'requested_ticks': args.ticks,
              'source_model_sha256': training.policy_checkpoint['sha256'],
              'source_config_sha256': training.configuration['config_sha256'],
              'checkpoint_sha256': anchor.artifacts['simulator_checkpoint'].digest,
              'source_route_sha256': anchor.artifacts['dense_route'].digest,
              'expert_revision': revision, 'pre_anchor_history_frames': len(history_frames),
              'training_ready': False, 'failure': None,
              'limitations': ['not a Bench2Drive event',
                              ('manual override after VAD-control replay; synthetic route; no ScenarioRunner' if mixed else
                               'standalone lane criterion and synthetic route; no ScenarioRunner' if real_criterion else
                               'synthetic trigger and route; no ScenarioRunner'),
                              'prefix reconstruction, not a native sensor snapshot',
                              'VAD hidden state is not restored or required for expert continuation',
                              'correction safety and training labels are not validated']}
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    original = client.get_world().get_settings()
    actors, sensors, tm, adapter = {}, {}, None, None
    old_hero = CarlaDataProvider.get_hero_actor
    try:
        print('Reconstructing controlled VAD anchor for PDM-Lite', flush=True)
        world, guard, specs, actors, tm = reactive.setup(client, recipe['map'], args.tm_port, recipe['tm_seed'],
            recipe['actors'], recipe['initial_weather'], recipe.get('tm_config'))
        if fixed_props.canonical(guard['records']) != recipe['fixed_props']:
            raise RuntimeError('fixed props differ')
        sensors, queues, nav_queues = navigation.start_sensors(world, actors, recipe['experimental_cameras'],
                                                               recipe['experimental_navigation'], six)
        for action in recipe['prefix']:
            obs, pixels, values = navigation.step(client, world, actors, action, queues, nav_queues, six)
        slot = navigation.NavigationCheckpoint(client, world, tm, actors, guard)
        slot.capture()
        if reactive.boundary(world, actors, reactive.traffic_labels(specs)) != recipe['boundary']:
            raise RuntimeError('reconstructed checkpoint boundary differs')
        source = source_frames[0]
        difference = first_difference(source.policy_context['sampled_simulation'], obs)
        source_nav = source.policy_context.get('navigation', {})
        if difference is not None or set(source_nav) != set(values) or any(
                source_nav[name].get('frame') != source.frame_number or source_nav[name].get('values') != values[name]
                for name in values):
            raise RuntimeError('anchor sampled state or navigation differs')
        report.update(boundary_exact=True, sampled_state_exact=True, navigation_exact=True)
        snap = world.get_snapshot()
        route_distance = actors['expert'].get_location().distance(route[0][0].location)
        if route_distance > 5.0:
            raise RuntimeError('saved route does not begin near reconstructed ego')
        report.update(route_points=len(route), route_start_distance_m=route_distance,
                      lookback_seconds=anchor.metadata.get('lookback_seconds'),
                      expert_file_sha256={name: file_digest(GARAGE / name) for name in
                          ('team_code/autopilot.py', 'team_code/config.py',
                           'team_code/speed_limits/{}_speed_limits.npy'.format(recipe['map']))})
        CarlaDataProvider.set_client(client)
        CarlaDataProvider.set_world(world)
        for actor in actors.values():
            CarlaDataProvider.register_actor(actor)
        CarlaDataProvider.on_carla_tick()
        # The restricted source ego has no hero role; bind the reconstructed ego locally.
        CarlaDataProvider.get_hero_actor = staticmethod(lambda: actors['expert'])
        adapter = PdmLiteAdapter(AutoPilot, CarlaDataProvider, config_path='', route_index=0,
            world=world, ego=actors['expert'], gps_route=gps, world_route=route,
            scenario_state=[], provenance={'revision': revision}, traffic_manager=tm)
        if world.get_snapshot().frame != snap.frame:
            raise RuntimeError('world advanced during expert initialization')
        start = actors['expert'].get_location()
        print('Recording six-camera PDM-Lite continuation', flush=True)
        with FeedbackStore(args.feedback_data) as store:
            current = store.get(args.anchor)
            if (current.artifacts['simulator_checkpoint'].digest != report['checkpoint_sha256'] or
                    current.artifacts['dense_route'].digest != report['source_route_sha256']):
                raise RuntimeError('source checkpoint or route changed')
            writer = ExpertObservationWriter(store, list(NAMES), args.ticks + 1)
            def append(index, applied):
                snapshot = world.get_snapshot()
                writer.append({'offset': index, 'source_frame': source_frames[index].frame_number,
                    'replay_frame': snapshot.frame, 'simulation_time_seconds': snapshot.timestamp.elapsed_seconds,
                    'state': obs, 'navigation': values, 'control_applied': applied}, pixels)
            append(0, None)
            for index in range(1, args.ticks + 1):
                if index % 10 == 0:
                    print('PDM continuation tick {} of {}'.format(index, args.ticks), flush=True)
                snapshot = world.get_snapshot()
                control = adapter.run_step({'imu': (snapshot.frame, values['IMU'])}, snapshot.timestamp.elapsed_seconds)
                if world.get_snapshot().frame != snapshot.frame:
                    raise RuntimeError('world advanced during expert inference')
                command = control_dict(control)
                obs, pixels, values = navigation.step(client, world, actors, command, queues, nav_queues, six)
                CarlaDataProvider.on_carla_tick()
                append(index, command)
            artifacts, manifest = writer.finish()
            report['comparison'] = compare_continuations(source_frames, manifest['frames'])
            report.update(ego_displacement_m=start.distance(actors['expert'].get_location()),
                          observation_frames=len(manifest['frames']), camera_images=len(NAMES)*len(manifest['frames']),
                          camera_size=[1600, 900], expert_provenance=adapter.provenance)
            rerun_id, correction_id = uuid.uuid4().hex, uuid.uuid4().hex
            report.update(rerun_id=rerun_id, correction_id=correction_id)
            report_artifact = store.put_artifact(json.dumps(report, indent=2, allow_nan=False).encode('utf-8'), 'application/json')
            rerun = Rerun(rerun_id, anchor_id=args.anchor, status='pending',
                state_match=Validation(status='accepted', metrics={'boundary_exact': True, 'sampled_state_exact': True,
                                                                    'navigation_exact': True}),
                simulator={'map': recipe['map'], 'scope': report['scope']}, seeds={'traffic_manager': recipe['tm_seed']},
                metadata={'limitations': report['limitations'], 'expert': adapter.provenance},
                artifacts={'source_route': current.artifacts['dense_route'], 'report': report_artifact})
            correction = Correction(correction_id, rerun_id=rerun.id, status='pending',
                provider={'name': 'PDM-Lite', **adapter.provenance},
                coordinate_frames={'states': 'CARLA world', 'controls': 'CARLA vehicle control'},
                validation=Validation(status='pending'),
                metadata={'training_ready': False, 'observation_frames': len(manifest['frames'])}, artifacts=artifacts)
            store.save(rerun, correction)
            report.update(rerun_id=rerun.id, correction_id=correction.id)
            (output / 'observation_manifest.json').write_bytes(store.read_artifact(artifacts['observation_manifest']))
            render_comparison(store, source_frames, correction, manifest, output / 'vad_source_pdm_six_cameras.mp4',
                              history_frames=history_frames, trigger_frame=store.get(trigger.frame_id).frame_number, source_label='VAD',
                              trigger_label=('CRITERION TRIGGER' if mixed or real_criterion else 'SYNTHETIC TRIGGER'))
        (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
        print(json.dumps(report, indent=2), flush=True)
    except Exception as exc:
        report['failure'] = {'type': type(exc).__name__, 'message': str(exc)}
        (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
        raise
    finally:
        if adapter is not None:
            adapter.close()
        CarlaDataProvider.get_hero_actor = old_hero
        multi.stop_cameras(sensors)
        reactive.close(tm, actors, args.tm_port)
        client.get_world().apply_settings(original)


if __name__ == '__main__':
    main()
