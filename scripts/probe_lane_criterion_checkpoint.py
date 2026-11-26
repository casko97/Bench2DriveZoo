#!/usr/bin/env python3
"""Test a real Bench2Drive lane criterion in the restricted checkpoint scene.

Recorded mode replays VAD controls. Steering mode applies a deliberate manual
control to exercise the criterion; it is not a VAD or benchmark evaluation.
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess

from probe_vad_checkpoint_source import (carla, cv2, np, six, navigation, reactive, multi, CarlaDataProvider)
import checkpoint_fixed_props as fixed_props
import checkpoint_rolling
from checkpoint_rolling_same_control_probe import first_difference
from agents.navigation.local_planner import RoadOption
from srunner.scenariomanager.scenarioatomics.atomic_criteria import OutsideRouteLanesTest
from srunner.scenariomanager.timer import GameTime
from srunner.scenariomanager.traffic_events import TrafficEvent
from feedback_pipeline.carla_triggers import CarlaTriggerAdapter
from feedback_pipeline.checkpoint_events import CheckpointEvents
from feedback_pipeline.controlled_route import deserialize_dense_route
from feedback_pipeline.store import FeedbackStore
from feedback_pipeline.vad_checkpoint_source import load_vad_source

NAMES = tuple(s['id'] for s in six.camera_configs())


def transform(location, rotation):
    return carla.Transform(carla.Location(**location), carla.Rotation(**rotation))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--feedback-data', required=True)
    p.add_argument('--anchor', required=True)
    p.add_argument('--output', required=True)
    p.add_argument('--port', required=True, type=int)
    p.add_argument('--tm-port', required=True, type=int)
    p.add_argument('--mode', choices=('recorded-vad-controls', 'manual-steering'), required=True)
    p.add_argument('--ticks', type=int, default=60)
    p.add_argument('--manual-steer', type=float, default=-.25)
    p.add_argument('--manual-throttle', type=float, default=.75)
    args = p.parse_args()
    if not 1 <= args.ticks <= 100 or not -1 <= args.manual_steer <= 1 or not 0 <= args.manual_throttle <= 1:
        p.error('invalid tick count or manual control')
    required = args.ticks if args.mode == 'recorded-vad-controls' else 1
    with FeedbackStore(args.feedback_data) as store:
        anchor, _, _, _, frames, recipe, route_data = load_vad_source(store, args.anchor, required, NAMES)
    reactive.validate_recipe(recipe, allow_experimental_camera=True)
    six.validate_camera_configs(recipe.get('experimental_cameras'))
    navigation.validate_navigation_config(recipe.get('experimental_navigation'))
    _, route = deserialize_dense_route(route_data, transform, RoadOption)
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    initial = client.get_world().get_settings()
    actors, sensors, tm, coordinator, writer = {}, {}, None, None, None
    original_set_dict = TrafficEvent.set_dict
    report = {'scope': 'restricted controlled scene; real OutsideRouteLanesTest; no ScenarioRunner restoration',
              'mode': args.mode, 'manual_control': ({'steer': args.manual_steer, 'throttle': args.manual_throttle}
                                                if args.mode == 'manual-steering' else None),
              'anchor_id': args.anchor, 'checkpoint_sha256': anchor.artifacts['simulator_checkpoint'].digest,
              'failure': None, 'limitations': ['standalone criterion, not a full Bench2Drive evaluation',
                  'criterion state starts at the reconstructed anchor', 'controlled manual steering is not VAD' if args.mode == 'manual-steering' else
                  'recorded VAD controls are replayed without rerunning VAD',
                  'real scenario actor lifecycle and criterion state are not restored']}
    try:
        print('Reconstructing the controlled anchor and criterion', flush=True)
        world, guard, specs, actors, tm = reactive.setup(client, recipe['map'], args.tm_port, recipe['tm_seed'],
            recipe['actors'], recipe['initial_weather'], recipe.get('tm_config'))
        if fixed_props.canonical(guard['records']) != recipe['fixed_props']:
            raise RuntimeError('fixed props differ')
        configs, nav_config = recipe['experimental_cameras'], recipe['experimental_navigation']
        sensors, queues, nav_queues = navigation.start_sensors(world, actors, configs, nav_config, six)
        reactive.SameEpisodeTrafficCheckpoint = navigation.NavigationCheckpoint
        original_prepare = reactive.prepare_running_checkpoint
        def prepare_with_sensors(*positional, **keyword):
            result, slot = original_prepare(*positional, **keyword)
            result['experimental_cameras'], result['experimental_navigation'] = configs, nav_config
            return result, slot
        reactive.prepare_running_checkpoint = prepare_with_sensors
        backend = checkpoint_rolling.ReactivePrefixBuffer(world, interval_seconds=.5, before_seconds=1.,
                                                          max_checkpoints=12, max_bytes=128 * 1024 * 1024)
        selected = []
        coordinator = CheckpointEvents(world, backend, {'client': client, 'traffic_manager': tm, 'actors': actors,
            'guard': guard, 'specs': specs, 'seed': recipe['tm_seed'], 'initial_weather': recipe['initial_weather'],
            'tm_config': recipe.get('tm_config')}, selected.append)
        observations = {}
        for action in recipe['prefix']:
            obs, pixels, values = navigation.step(client, world, actors, action, queues, nav_queues, six)
            observations[world.get_snapshot().frame] = {'state': obs, 'navigation': values}
            coordinator.observe(action)
        if reactive.boundary(world, actors, reactive.traffic_labels(specs)) != recipe['boundary']:
            raise RuntimeError('anchor boundary differs')
        difference = first_difference(frames[0].policy_context['sampled_simulation'], obs)
        if difference is not None:
            raise RuntimeError('anchor sampled state differs: {}'.format(difference))
        CarlaDataProvider.set_client(client)
        CarlaDataProvider.set_world(world)
        for actor in actors.values():
            CarlaDataProvider.register_actor(actor)
        CarlaDataProvider.on_carla_tick()
        GameTime.restart()
        GameTime.on_carla_tick(world.get_snapshot().timestamp)
        criterion = OutsideRouteLanesTest(actors['expert'], route)
        class ProbeEvents(list):
            def append(self, event):
                super().append(event)
                event._checkpoint_probe_event = True
        criterion.events = ProbeEvents()
        adapter = CarlaTriggerAdapter(str(output / 'feedback_triggers.jsonl'))
        adapter.reset({'scenario': 'controlled-lane-criterion', 'control_mode': args.mode})
        adapter.on_trigger = coordinator.trigger
        def criterion_set_dict(event, dictionary):
            original_set_dict(event, dictionary)
            if getattr(event, '_checkpoint_probe_event', False):
                snap = world.get_snapshot()
                adapter.benchmark_event(event, 'updated', GameTime.get_frame(), snap.timestamp.elapsed_seconds)
        TrafficEvent.set_dict = criterion_set_dict
        raw_video = output / 'front_camera.mpeg4.tmp.mp4'
        writer = cv2.VideoWriter(str(raw_video), cv2.VideoWriter_fourcc(*'mp4v'), 20, (640, 360))
        if not writer.isOpened():
            raise RuntimeError('could not create camera video')
        comparisons, samples = [], []
        print('Running standalone lane criterion on {}'.format(args.mode), flush=True)
        for index in range(args.ticks):
            action = (frames[index].policy_context['action_for_next_tick'] if args.mode == 'recorded-vad-controls'
                      else {'throttle': args.manual_throttle, 'steer': args.manual_steer})
            obs, pixels, values = navigation.step(client, world, actors, action, queues, nav_queues, six)
            coordinator.observe(action)
            CarlaDataProvider.on_carla_tick()
            snapshot = world.get_snapshot()
            observations[snapshot.frame] = {'state': obs, 'navigation': values}
            GameTime.on_carla_tick(snapshot.timestamp)
            criterion.update()
            position = actors['expert'].get_location()
            waypoint = world.get_map().get_waypoint(position, lane_type=carla.LaneType.Driving)
            samples.append({'offset': index + 1, 'frame': snapshot.frame,
                'outside_lane_active': criterion._outside_lane_active, 'wrong_lane_active': criterion._wrong_lane_active,
                'location': [position.x, position.y, position.z],
                'driving_center_distance_m': position.distance(waypoint.transform.location),
                'driving_lane_width_m': waypoint.lane_width})
            if args.mode == 'recorded-vad-controls':
                comparisons.append(first_difference(frames[index + 1].policy_context['sampled_simulation'], obs))
            image = cv2.resize(pixels['CAM_FRONT'], (640, 360), interpolation=cv2.INTER_AREA)
            cv2.rectangle(image, (0, 0), (639, 27), (0, 0, 0), -1)
            cv2.putText(image, args.mode + ' | standalone criterion', (5, 19), cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 255, 255), 1)
            writer.write(image)
            if selected:
                break
        writer.release(); writer = None
        subprocess.run(['ffmpeg', '-hide_banner', '-loglevel', 'error', '-n', '-i', str(raw_video),
            '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', '-an', str(output / 'front_camera.mp4')], check=True)
        raw_video.unlink()
        events = []
        for event in selected:
            checkpoint = event['_checkpoint']
            events.append({'frame': event['frame'], 'type': event['type'], 'evidence': event['evidence'],
                           'checkpoint': {key: value for key, value in checkpoint.items() if key != 'recipe_bytes'}})
            if checkpoint.get('status') == 'captured':
                data = checkpoint['recipe_bytes']
                if hashlib.sha256(data).hexdigest() != checkpoint['sha256']:
                    raise RuntimeError('selected checkpoint digest differs')
                reactive.validate_recipe(json.loads(data), allow_experimental_camera=True)
                (output / 'selected_checkpoint.json').write_bytes(data)
                reference = observations.get(checkpoint['frame'])
                if reference is None:
                    raise RuntimeError('selected checkpoint observation is missing')
                reference_data = json.dumps(reference, allow_nan=False, sort_keys=True).encode('utf-8')
                (output / 'selected_reference.json').write_bytes(reference_data)
                report['selected_checkpoint_file'] = 'selected_checkpoint.json'
                report['selected_reference_sha256'] = hashlib.sha256(reference_data).hexdigest()
                report['selected_reference_origin'] = 'same live criterion run'
        report.update(boundary_exact=True, sampled_anchor_exact=True, completed_ticks=len(samples),
            recorded_states_exact=(all(item is None for item in comparisons) if comparisons else None),
            criterion_status=criterion.test_status, actual_criterion_events=len(criterion.events),
            accepted_triggers=len(events), events=events, samples=samples)
        if events and any(event['checkpoint']['status'] != 'captured' for event in events):
            raise RuntimeError('criterion event did not select a checkpoint')
        if args.mode == 'recorded-vad-controls' and not report['recorded_states_exact']:
            raise RuntimeError('recorded control replay state differs')
        if args.mode == 'manual-steering' and not events:
            raise RuntimeError('manual steering did not produce a criterion event')
        (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
        print(json.dumps({key: value for key, value in report.items() if key != 'samples'}, indent=2), flush=True)
    except Exception as exc:
        report['failure'] = {'type': type(exc).__name__, 'message': str(exc)}
        (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False))
        raise
    finally:
        TrafficEvent.set_dict = original_set_dict
        if writer is not None:
            writer.release()
        if coordinator is not None:
            coordinator.close()
        multi.stop_cameras(sensors)
        reactive.close(tm, actors, args.tm_port)
        client.get_world().apply_settings(initial)


if __name__ == '__main__':
    main()
