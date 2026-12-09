#!/usr/bin/env python3
"""Reconstruct one restricted controlled root bundle in a fresh process."""
import argparse
import copy
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla
import py_trees
import checkpoint_fixed_props as fixed_props
import checkpoint_scenario_bundle as common
import checkpoint_tm_lifecycle_experiment as lifecycle
import checkpoint_tm_mutation_recorder as mutation
import checkpoint_tm_prefix_reconstruction as prefix
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from srunner.scenariomanager.scenarioatomics.atomic_behaviors import ScenarioTriggerer, ScenarioTimeout
from srunner.scenariomanager.scenarioatomics.atomic_criteria import ScenarioTimeoutTest
from srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions import DriveDistance
from srunner.scenariomanager.timer import GameTime
from feedback_pipeline.controlled_lifecycle_road import ControlledLifecycleRoad
from feedback_pipeline.controlled_root_bootstrap import restore_route
from feedback_pipeline.controlled_root_continuation import require_matching_continuation
from feedback_pipeline.controlled_root_lifecycle_evidence import validate_root_lifecycle_evidence
from feedback_pipeline.controlled_root_reconstruction_bundle import validate_bundle
from feedback_pipeline.controlled_root_replay_sink import ControlledRootReplaySink
from feedback_pipeline.controlled_camera_capture import ControlledCameraCapture
from feedback_pipeline.controlled_root_policy_route import carla_route_alignment
from feedback_pipeline.controlled_navigation_capture import ControlledNavigationCapture
from feedback_pipeline.controlled_vad_policy import validate_boundary_navigation
from feedback_pipeline.pdm_worker_client import PdmWorkerClient
from feedback_pipeline.controlled_root_pdm_rollout import ControlledPdmDecisionStream, reference_expert_locations
from feedback_pipeline.controlled_control_observation import observe_control, summarize_control_observations
from checkpoint_tm_reactive_probe import record_step
from feedback_pipeline.controlled_route_root import build_controlled_route_root
from feedback_pipeline.controlled_scenario_sequence import build_scenario_sequence
from feedback_pipeline.controlled_tm_lifecycle_speed_journal import project_lifecycle_speed
from feedback_pipeline.running_scenario_triggerer import validate_triggerer_environment
from feedback_pipeline.scenario_triggerer_compare import (summarize_continuations, summarize_drive_distance,
    summarize_scenario_timeout, summarize_timeout_criterion, summarize_scenario_sequence, summarize_linked_start,
    summarize_route_root)
from scripts.probe_reactive_tm_road_reconstruction import configure_road, reset_provider
from scripts.probe_recorded_tm_lifecycle_speed_prefix import LifecycleTrafficManagerSink, sample, sync_provider_actors
from scripts.probe_reconstructed_scenario_triggerer import continuation
from scripts.probe_root_recorded_lifecycle_prefix import capture_semantic_root_snapshots, observe_controlled_sensors


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bundle', required=True, type=Path)
    parser.add_argument('--port', required=True, type=int)
    parser.add_argument('--tm-port', required=True, type=int)
    parser.add_argument('--output-dir', required=True, type=Path)
    parser.add_argument('--confirm-dedicated-server', required=True, action='store_true')
    parser.add_argument('--record-cameras', action='store_true',
                        help='record the camera schedule stored in the bundle')
    parser.add_argument('--record-navigation', action='store_true',
                        help='record the navigation schedule stored in the bundle')
    parser.add_argument('--pdm-python', type=Path,
                        help='initialize PDM-Lite and record one unapplied boundary proposal')
    parser.add_argument('--pdm-rollout-ticks', type=int,
                        help='apply PDM controls for 1–100 ticks from the selected boundary')
    args = parser.parse_args()
    bundle = validate_bundle(json.loads(args.bundle.read_text()))
    payload = bundle['payload']
    camera_config = payload.get('camera_plan')
    if bool(camera_config) != args.record_cameras:
        parser.error('--record-cameras must match whether the bundle contains a camera plan')
    navigation_config = payload.get('navigation_plan')
    if bool(navigation_config) != args.record_navigation:
        parser.error('--record-navigation must match whether the bundle contains a navigation plan')
    if args.pdm_python and (not navigation_config or 'policy_route' not in payload or not args.pdm_python.is_file()):
        parser.error('--pdm-python requires a valid executable, navigation plan and policy route')
    if args.pdm_rollout_ticks is not None and (not args.pdm_python or not 1 <= args.pdm_rollout_ticks <= 100):
        parser.error('--pdm-rollout-ticks requires --pdm-python and must be between 1 and 100')
    candidate, journal, tree = payload['candidate'], payload['full_journal'], payload['tree_spec']
    bootstrap, expected = candidate['bootstrap'], payload['final_state']
    selected_tick = len(candidate['journal']['frames'])
    if args.pdm_rollout_ticks is not None:
        reference_locations = reference_expert_locations(payload, selected_tick, args.pdm_rollout_ticks)
    declared = {'actors': journal['actors'], 'initial': journal['initial'], 'tm_config': journal['tm_config'],
                'frames': [{'events': frame['events'], 'control': frame['control']} for frame in journal['frames']]}
    catalog, _ = lifecycle.validate_journal(declared, bootstrap['map'])
    route, registry = restore_route(bootstrap, lambda point: carla.Transform(
        carla.Location(x=point['x'], y=point['y'], z=point['z']),
        carla.Rotation(pitch=point['pitch'], yaw=point['yaw'], roll=point['roll'])))
    names = [name for name, _ in registry]
    if names[0] != tree['route_variable']:
        raise ValueError('controlled route variable differs from trigger registry')
    args.output_dir.mkdir(parents=True, exist_ok=False)
    report = {'scope': 'separate-process controlled root reconstruction; not a benchmark checkpoint',
              'bundle_sha256': bundle['payload_sha256'], 'failure': None,
              'limitations': ['controlled tree and one-lane traffic subset only; lifecycle/provider updates are manual',
                  'recorded ego controls and journal-checked traffic speed requests are reused',
                  'no full ScenarioRunner worker, actual infraction, sensors, VAD/PDM or alternate policy',
                  'matching observations do not establish hidden simulator or Traffic Manager state']}
    if args.pdm_rollout_ticks is not None:
        report['limitations'].remove('recorded ego controls and journal-checked traffic speed requests are reused')
        report['limitations'].remove('no full ScenarioRunner worker, actual infraction, sensors, VAD/PDM or alternate policy')
        report['limitations'].extend(['recorded ego controls and journal-checked road speeds are reused only before takeover',
            'no full ScenarioRunner worker, actual infraction, VAD rollout or recovered Garage scenario state',
            'the synthetic callback is not reproduced and the 6 m center-distance guard is not collision validation'])
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    actors, tm, cameras, navigation, pdm_worker = {}, None, None, None, None
    original_settings = client.get_world().get_settings()
    try:
        specs = [spec for spec in journal['actors'] if spec['id'] in journal['initial']]
        config = {name: journal['tm_config'][name] for name in journal['initial'] if name != 'expert'}
        world, guard, _, actors, tm = prefix.setup(client, bootstrap['map'], args.tm_port, bootstrap['tm_seed'],
                                                   specs, bootstrap['weather'], config)
        if (world.id == expected['source_episode'] or fixed_props.canonical(guard['records']) != bootstrap['fixed_props'] or
                common.fingerprint(bootstrap['map']) != bootstrap['identity']):
            raise RuntimeError('fresh episode, fixed props or world identity differs')
        if args.pdm_python:
            pdm_worker = PdmWorkerClient(args.pdm_python.absolute(), Path(__file__).parent / 'pdm_reactive_worker.py',
                port=args.port, tm_port=args.tm_port, episode_id=world.id, log_path=args.output_dir / 'pdm_worker.log')
        initial_ids = {name: actor.id for name, actor in actors.items()}
        attributes = {name: dict(actor.attributes) for name, actor in actors.items()}
        reset_provider(world, actors)
        CarlaDataProvider._map = world.get_map()
        board = py_trees.blackboard.Blackboard()
        for key in names + ['ScenarioTimeout_' + tree['scenario_name'], 'AC_SwitchActorBlockedTest']:
            board.__dict__.pop(key, None)
        GameTime.restart()
        recorder = mutation.MutationRecorder(world)
        rows, root_rows, live_root = [], [], None
        plan = candidate['journal']['frames'] + journal['frames'][selected_tick:]
        for index, frame in enumerate(plan):
            recorder.begin_tick(frame['control'])
            previous = dict(actors)
            lifecycle.apply_events(world, actors, tm, args.tm_port, catalog, journal['tm_config'], frame['events'], recorder.invoke)
            sync_provider_actors(previous, actors)
            for name, actor in actors.items():
                attributes.setdefault(name, dict(actor.attributes))
            if live_root is not None:
                active = {name: actors[name] for name in lifecycle.active_traffic(actors, catalog)}
                sink.actors = actors
                road._road_dict['probe-lane'].actors = list(active.values())
                road._actors_speed_perc = {actor: road._actors_speed_perc.get(actor, 50.) for actor in active.values()}
                if list(background.actors.items()) != list(active.items()):
                    background.replace_actors(active)
                sink.begin_frame(frame['speed_updates'])
                live_root.tick_once()
                sink.finish_frame()
            elif frame['speed_updates']:
                raise RuntimeError('first replay tick must have no background requests')
            recorder.apply_control_and_tick(client, actors['expert'])
            CarlaDataProvider.on_carla_tick()
            GameTime.on_carla_tick(world.get_snapshot().timestamp)
            if GameTime.get_frame() != world.get_snapshot().frame:
                raise RuntimeError('GameTime frame does not match the sampled world frame')
            if live_root is None:
                distance = DriveDistance(actors['expert'], tree['distance_m'])
                timeout = ScenarioTimeout(tree['timeout_seconds'], tree['scenario_name'])
                parallel = py_trees.composites.Parallel('controlled', policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ONE)
                parallel.add_children([distance, timeout])
                sequence = build_scenario_sequence(parallel, tree['route_variable'])
                for name in names[1:]:
                    board.set(name, False)
                triggerer = ScenarioTriggerer(actors['expert'], route, list(registry), tree['trigger_distance_m'])
                validate_triggerer_environment(triggerer, board)
                criterion = ScenarioTimeoutTest(actors['expert'], tree['scenario_name'])
                background = ControlledLifecycleRoad()
                live_root = build_controlled_route_root(triggerer, sequence, criterion, tree['route_variable'], background)
                live_root.tick_once()
                road = configure_road(world, actors['expert'], actors['traffic'], tm)
                sink = ControlledRootReplaySink(recorder, tm, actors)
                road._tm = sink
                background.attach(road, {'traffic': actors['traffic']})
            root_rows.append({'tick': index + 1, 'root_status': live_root.status.name,
                              'background': copy.deepcopy(background.last)})
            rows.append(sample(world, actors, catalog))
            if cameras is None and camera_config and index + 1 == camera_config['spawn_after_tick']:
                cameras = ControlledCameraCapture(world, actors['expert'], carla, args.output_dir / 'replay_cameras',
                                                  camera_configs=camera_config['configs'])
            if navigation is None and navigation_config and index + 1 == navigation_config['spawn_after_tick']:
                navigation = ControlledNavigationCapture(world, actors['expert'], carla, navigation_config['config'])
            if camera_config and index + 1 >= camera_config['first_capture_tick']:
                cameras.observe(world.get_snapshot(), 'prefix')
            if navigation_config and index + 1 >= navigation_config['first_capture_tick']:
                navigation.observe(world.get_snapshot(), 'prefix')
            if index + 1 == selected_tick:
                current_frame = world.get_snapshot().frame
                projected = project_lifecycle_speed(recorder.export(), journal['actors'], journal['initial'], initial_ids,
                                                    journal['tm_config'], args.tm_port, mutation.derive_controlled_journal)
                boundary = {'sample': rows[-1], 'root_snapshots': capture_semantic_root_snapshots(
                    live_root, triggerer, distance, timeout, parallel, sequence, board, tree['route_variable'])}
                if (projected != candidate['journal'] or root_rows != candidate['root_observations'] or
                        boundary != candidate['boundary_state'] or world.get_snapshot().frame != current_frame):
                    report['boundary_difference'] = {'expected': candidate['boundary_state'], 'actual': boundary}
                    raise RuntimeError('selected boundary does not match saved source')
                report.update(selected_boundary_exact=True, selected_tick=selected_tick,
                              selected_target_frame=current_frame,
                              trigger_after_selected_ticks=payload['trigger_frame'] - candidate['frame'])
                if 'policy_route' in payload:
                    policy_route = payload['policy_route']
                    alignment = carla_route_alignment(policy_route, actors['expert'].get_transform(), carla)
                    if world.get_snapshot().frame != current_frame:
                        raise RuntimeError('world advanced during policy route validation')
                    common.atomic_create(args.output_dir / 'policy_route.json', policy_route['points'])
                    report.update(policy_route_scope=policy_route['scope'], policy_route_points=len(policy_route['points']),
                                  policy_route_alignment=alignment)
                if navigation_config:
                    source_index = selected_tick - navigation_config['first_capture_tick']
                    validate_boundary_navigation(payload['source_navigation']['frames'][source_index],
                                                 navigation.rows[-1], current_frame)
                    report['selected_boundary_navigation_exact'] = True
                if pdm_worker is not None:
                    snapshot = world.get_snapshot()
                    pdm_worker.initialize(ego_id=actors['expert'].id, actor_ids=[actor.id for actor in actors.values()],
                        route=(args.output_dir / 'policy_route.json').resolve(), frame=current_frame, align_route=True)
                    imu = navigation.rows[-1]['IMU']
                    if imu['frame'] != current_frame:
                        raise RuntimeError('PDM IMU does not match the selected boundary frame')
                    action = pdm_worker.step(current_frame, snapshot.timestamp.elapsed_seconds, imu['values'])
                    if world.get_snapshot().frame != current_frame:
                        raise RuntimeError('world advanced during PDM boundary inference')
                    report['pdm_provenance'] = pdm_worker.provenance
                    if args.pdm_rollout_ticks is None:
                        common.atomic_create(args.output_dir / 'pdm_boundary_proposal.json', {
                            'scope': 'one PDM-Lite proposal at a controlled boundary; not applied',
                            'frame': current_frame, 'imu': imu['values'], 'control': action,
                            'provenance': pdm_worker.provenance})
                        report.update(pdm_boundary_proposal_recorded=True, pdm_proposal_applied=False)
                        pdm_worker.close()
                        pdm_worker = None
                    else:
                        first_pdm_action = action
                        break
        if args.pdm_rollout_ticks is not None:
            if (not report.get('selected_boundary_exact') or not report.get('selected_boundary_navigation_exact') or
                    rows != payload['prefix_samples'][:selected_tick] or root_rows != candidate['root_observations'] or
                    attributes != bootstrap['actor_attributes']):
                raise RuntimeError('PDM takeover prefix does not match the saved boundary evidence')
            report.update(prefix_exact=True, prefix_ticks=len(rows), pdm_control_attempted=False)
            road._tm = LifecycleTrafficManagerSink(tm, actors['traffic_new'])
            stream = ControlledPdmDecisionStream(pdm_worker, world, navigation, first_pdm_action)
            observations, rollout = [], []
            anchor_location = candidate['boundary_state']['sample']['boundary']['vehicles']['expert']['location']
            for index in range(args.pdm_rollout_ticks):
                decision = stream.next()
                if live_root.status != py_trees.common.Status.RUNNING:
                    raise RuntimeError('controlled root stopped during PDM rollout')
                live_root.tick_once()
                report['pdm_control_attempted'] = True
                physics = record_step(client, world, {'expert': actors['expert'], 'traffic': actors['traffic_new']},
                                      decision['requested_control'])
                report['pdm_proposal_applied'] = True
                snapshot = world.get_snapshot()
                CarlaDataProvider.on_carla_tick()
                GameTime.on_carla_tick(snapshot.timestamp)
                if GameTime.get_frame() != snapshot.frame:
                    raise RuntimeError('GameTime frame does not match the PDM rollout')
                observe_controlled_sensors(snapshot, 'continuation', cameras, navigation)
                actual = actors['expert'].get_control()
                observed = {name: getattr(actual, name) for name in
                            ('throttle', 'steer', 'brake', 'hand_brake', 'reverse', 'manual_gear_shift', 'gear')}
                control = observe_control(decision['frame'], snapshot.frame, decision['requested_control'], observed)
                if not control['matches']:
                    raise RuntimeError('observed ego control differs from the PDM request')
                observations.append(control)
                source_location = reference_locations[index]
                position = physics['states']['expert']['location']
                rollout.append({'tick': index + 1, 'decision': decision, 'control_observation': control,
                    'physics': physics, 'source_expert_location': source_location,
                    'ego_position_difference_m': math.dist(position, source_location),
                    'background_road': copy.deepcopy(background.last), 'root_status': live_root.status.name})
            pdm_worker.close()
            pdm_worker = None
            if cameras is not None:
                manifest = cameras.finish()
                cameras = None
                report['camera_frames'] = len(manifest['frames'])
            nav_manifest = navigation.finish(args.output_dir / 'replay_navigation.json')
            navigation = None
            common.atomic_create(args.output_dir / 'pdm_rollout.json', {
                'scope': 'controlled PDM-Lite rollout from the selected boundary; not a benchmark event',
                'source_boundary_frame': candidate['frame'], 'target_boundary_frame': report['selected_target_frame'],
                'source_trigger_after_ticks': payload['trigger_frame'] - candidate['frame'],
                'pdm_provenance': report['pdm_provenance'], 'ticks': rollout})
            fixed_props.validate_current(world, guard)
            report.update(policy='PDM-Lite', pdm_rollout_ticks=len(rollout), navigation_frames=len(nav_manifest['frames']),
                control_observations=summarize_control_observations(observations),
                pdm_ego_displacement_m=math.dist(anchor_location, rollout[-1]['physics']['states']['expert']['location']),
                source_ego_displacement_m=math.dist(anchor_location, reference_locations[-1]),
                max_source_position_difference_m=max(row['ego_position_difference_m'] for row in rollout),
                min_center_distance_m=min(row['physics']['center_distance_m'] for row in rollout),
                synthetic_trigger_reproduced=False)
            print(json.dumps({key: report[key] for key in ('selected_boundary_exact', 'policy', 'pdm_rollout_ticks',
                'control_observations', 'pdm_ego_displacement_m', 'source_ego_displacement_m',
                'max_source_position_difference_m', 'min_center_distance_m')}, indent=2))
            return
        trace = recorder.export()
        common.atomic_create(args.output_dir / 'replay_observations.json', trace)
        common.atomic_create(args.output_dir / 'replay_root_observations.json', {'observations': root_rows})
        projected = project_lifecycle_speed(trace, journal['actors'], journal['initial'], initial_ids,
                                            journal['tm_config'], args.tm_port, mutation.derive_controlled_journal)
        validate_root_lifecycle_evidence(journal, root_rows)
        if (projected != journal or attributes != bootstrap['actor_attributes'] or
                rows != payload['prefix_samples'] or root_rows != payload['root_observations']):
            raise RuntimeError('reconstructed prefix or actor attributes differ from saved evidence')
        final = capture_semantic_root_snapshots(live_root, triggerer, distance, timeout, parallel, sequence, board, tree['route_variable'])
        source_final = {key: copy.deepcopy(expected[key]) for key in ('triggerer', 'distance', 'timeout', 'parallel', 'sequence', 'criterion', 'root')}
        del source_final['timeout']['source_game_time']
        if final != source_final:
            report['final_boundary_difference'] = {'expected': source_final, 'actual': final}
            raise RuntimeError('final controlled root snapshots differ')
        road._tm = LifecycleTrafficManagerSink(tm, actors['traffic_new'])
        target = continuation(client, world, {'expert': actors['expert'], 'traffic': actors['traffic_new']},
            triggerer, board, len(payload['continuation']), distance, parallel, timeout,
            live_root.children[1].children[1], criterion, tree['route_variable'], sequence,
            True, live_root, background, root_before_step=True,
            after_tick=(lambda snapshot: observe_controlled_sensors(snapshot, 'continuation', cameras, navigation))
                       if cameras or navigation else None)
        if cameras is not None:
            manifest = cameras.finish()
            cameras = None
            report['camera_frames'] = len(manifest['frames'])
        if navigation is not None:
            nav_manifest = navigation.finish(args.output_dir / 'replay_navigation.json')
            navigation = None
            report['navigation_frames'] = len(nav_manifest['frames'])
        source = payload['continuation']
        summary = summarize_continuations(source, target, names)
        del summary['completed_first_scenario_remained_inactive']
        summary.update(summarize_linked_start(source, target, tree['route_variable']))
        summary.update(summarize_drive_distance(source, target))
        summary.update(summarize_scenario_timeout(source, target))
        summary.update(summarize_timeout_criterion(source, target))
        summary.update(summarize_scenario_sequence(source, target))
        summary.update(summarize_route_root(source, target))
        summary['background_road_exact'] = [row['background_road'] for row in source] == [row['background_road'] for row in target]
        report.update(summary=summary, reconstructed=target, reconstructed_prefix=rows)
        require_matching_continuation(summary, len(source))
        fixed_props.validate_current(world, guard)
        report.update(prefix_exact=True, final_boundary_exact=True, continuation_exact=True,
                      prefix_ticks=len(rows), continuation_ticks=len(target),
                      source_episode=expected['source_episode'], reconstructed_episode=world.id,
                      reconstructed_actor_ids={name: actor.id for name, actor in actors.items()})
        print(json.dumps({key: report[key] for key in ('selected_tick', 'prefix_exact', 'continuation_exact', 'summary')}, indent=2))
    except Exception as exc:
        report['failure'] = {'type': type(exc).__name__, 'message': str(exc)}
        raise
    finally:
        try:
            if cameras is not None:
                cameras.close()
            if navigation is not None:
                navigation.close()
            if pdm_worker is not None:
                pdm_worker.close()
            prefix.close(tm, actors, args.tm_port, lifecycle.active_traffic(actors, catalog) if actors else None)
            client.get_world().apply_settings(original_settings)
        finally:
            common.atomic_create(args.output_dir / 'report.json', report)


if __name__ == '__main__':
    main()
