#!/usr/bin/env python3
"""Record a controlled root with background actor lifecycle and speed calls."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla
import py_trees
import checkpoint_fixed_props as fixed_props
import checkpoint_scenario_bundle as common
import checkpoint_tm_mutation_recorder as mutation
import checkpoint_tm_lifecycle_experiment as lifecycle
import checkpoint_tm_prefix_reconstruction as prefix
from probe_checkpoint_tm_lifecycle import build_journal
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from srunner.scenariomanager.scenarioatomics.atomic_behaviors import ScenarioTriggerer, ScenarioTimeout
from srunner.scenariomanager.scenarioatomics.atomic_criteria import ScenarioTimeoutTest
from srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions import DriveDistance
from srunner.scenariomanager.timer import GameTime
from srunner.scenarios.background_activity import BackgroundBehavior
from feedback_pipeline.background_road_membership_probe import capture_road_membership, restore_road_membership
from feedback_pipeline.background_road_speed_probe import capture_road_speed_inputs, build_road_speed_probe
from feedback_pipeline.controlled_lifecycle_road import (ControlledLifecycleRoad, capture_lifecycle_road,
                                                         restore_lifecycle_road)
from feedback_pipeline.controlled_route_root import (build_controlled_route_root, capture_controlled_route_root,
                                                     restore_controlled_route_root)
from feedback_pipeline.controlled_scenario_parallel import capture_running_parallel, restore_running_parallel
from feedback_pipeline.controlled_scenario_sequence import (build_scenario_sequence, capture_scenario_sequence,
                                                             restore_scenario_sequence)
from feedback_pipeline.controlled_tm_lifecycle_speed_journal import project_lifecycle_speed
from feedback_pipeline.controlled_root_lifecycle_evidence import validate_root_lifecycle_evidence
from feedback_pipeline.controlled_root_replay_sink import ControlledRootReplaySink
from feedback_pipeline.controlled_root_continuation import require_matching_continuation
from feedback_pipeline.controlled_root_journal_buffer import (ControlledRootJournalBuffer, make_root_journal_candidate,
                                                              validate_root_journal_candidate, BOOTSTRAP_SCHEMA)
from feedback_pipeline.controlled_reactive_boundary import canonical_bytes
from feedback_pipeline.controlled_root_bootstrap import make_bootstrap, restore_route
from feedback_pipeline.controlled_root_reconstruction_bundle import TREE_SPEC, make_bundle, validate_bundle
from feedback_pipeline.controlled_root_camera_plan import camera_plan
from feedback_pipeline.controlled_camera_capture import ControlledCameraCapture
from feedback_pipeline.controlled_root_policy_route import make_policy_route, carla_route_alignment
from feedback_pipeline.controlled_route import serialize_dense_route
from feedback_pipeline.controlled_root_navigation_plan import navigation_plan
from feedback_pipeline.controlled_navigation_capture import ControlledNavigationCapture
from feedback_pipeline.controlled_vad_policy import validate_boundary_navigation
from feedback_pipeline.controlled_control_observation import observe_control, summarize_control_observations
from feedback_pipeline.checkpoint_events import CheckpointEvents
from feedback_pipeline.carla_triggers import CarlaTriggerAdapter
from feedback_pipeline.drive_distance_checkpoint import capture_drive_distance, restore_drive_distance
from feedback_pipeline.provider_cache_probe import capture_provider_cache, restore_provider_cache
from feedback_pipeline.running_scenario_triggerer import (capture_running_triggerer, restore_running_triggerer,
                                                            validate_triggerer_environment)
from feedback_pipeline.scenario_timeout_checkpoint import capture_scenario_timeout, restore_scenario_timeout
from feedback_pipeline.scenario_timeout_criterion import capture_timeout_criterion, restore_timeout_criterion
from feedback_pipeline.scenario_triggerer_compare import (summarize_continuations, summarize_drive_distance,
    summarize_scenario_timeout, summarize_timeout_criterion, summarize_scenario_sequence, summarize_linked_start,
    summarize_route_root)
from scripts.probe_reactive_tm_road_reconstruction import configure_road, reset_provider
from scripts.probe_recorded_tm_lifecycle_speed_prefix import (RecordedTrafficManager, LifecycleTrafficManagerSink,
    sample, sync_provider_actors)
from scripts.probe_reconstructed_scenario_triggerer import continuation, make_route


def capture_semantic_root_snapshots(root, triggerer, distance, timeout, parallel, sequence, board, route_variable):
    timeout_state = capture_scenario_timeout(timeout, board)
    del timeout_state['source_game_time']  # Episode clock origins may differ.
    return {'triggerer': capture_running_triggerer(triggerer, board),
            'distance': capture_drive_distance(distance), 'timeout': timeout_state,
            'parallel': capture_running_parallel(parallel),
            'sequence': capture_scenario_sequence(sequence, board, route_variable),
            'criterion': capture_timeout_criterion(root.children[1].children[1], board, route_variable),
            'root': capture_controlled_route_root(root, board, route_variable)}


def observe_controlled_sensors(snapshot, phase, cameras, navigation):
    if cameras is not None:
        cameras.observe(snapshot, phase)
    if navigation is not None:
        navigation.observe(snapshot, phase)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--tm-port', type=int, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    parser.add_argument('--suffix-frames', type=int, default=80)
    parser.add_argument('--replay-live-root', action='store_true',
                        help='also reconstruct and tick the controlled root during prefix replay')
    parser.add_argument('--continue-live-root', action='store_true',
                        help='continue the replayed root instead of restoring a separate root at the boundary')
    parser.add_argument('--synthetic-prefix-trigger', action='store_true',
                        help='select a timed root journal candidate using a synthetic trigger')
    parser.add_argument('--replay-selected-boundary', action='store_true',
                        help='reconstruct the selected journal boundary and simulate its recorded suffix')
    parser.add_argument('--record-cameras', action='store_true',
                        help='record synchronized source and replay RGB footage in a rendered CARLA server')
    parser.add_argument('--record-policy-route', action='store_true',
                        help='persist a synthetic dense GPS/world route for a future policy takeover')
    parser.add_argument('--record-navigation', action='store_true',
                        help='record seeded GNSS/IMU and sampled speed for the selected boundary')
    parser.add_argument('--trigger-lookback-seconds', type=float, default=1.0)
    args = parser.parse_args()
    if args.continue_live_root and not args.replay_live_root:
        parser.error('--continue-live-root requires --replay-live-root')
    if args.replay_selected_boundary and not (args.synthetic_prefix_trigger and args.replay_live_root and args.continue_live_root):
        parser.error('--replay-selected-boundary requires the synthetic trigger, live replay and live continuation')
    if args.record_cameras and not args.replay_selected_boundary:
        parser.error('--record-cameras requires --replay-selected-boundary')
    if args.record_policy_route and not args.replay_selected_boundary:
        parser.error('--record-policy-route requires --replay-selected-boundary')
    if args.record_navigation and not args.record_policy_route:
        parser.error('--record-navigation requires --record-policy-route')
    source_navigation_plan = navigation_plan() if args.record_navigation else None
    if not 1 <= args.suffix_frames <= 100:
        raise ValueError('suffix frames must be between 1 and 100')
    args.output_dir.mkdir(parents=True, exist_ok=False)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    original_settings = client.get_world().get_settings()
    actors, tm, catalog, source_cameras, replay_cameras, source_nav, replay_nav = {}, None, None, None, None, None, None
    report = {'scope': 'controlled root and recorded lifecycle-speed prefix; not a benchmark checkpoint', 'failure': None,
        'limitations': ['only explicitly routed lifecycle, desired-speed and expert-control operations are recorded',
            'root and background road subset are manually assembled; no dynamic scenario worker',
            'actor lifecycle, provider registration and road membership are manually synchronized',
            'first prefix tick has no road speed command; background is attached after provider refresh',
            'route and trigger registry are reused; the target tree is restored rather than replayed during prefix',
            'no full background update, other TM operations, sensors, VAD/PDM or collision validation',
            'matching sampled observations do not prove hidden simulator or TM state equality']}
    if args.replay_live_root:
        report['limitations'].remove('route and trigger registry are reused; the target tree is restored rather than replayed during prefix')
        report['limitations'].append('route and trigger registry are reused; ' + (
            'the replayed root continues without boundary restoration' if args.continue_live_root else
            'the prefix root is separately checked and the continuation root is restored'))
    report['continuation_root_mode'] = 'replayed' if args.continue_live_root else 'restored'
    try:
        print('Preparing source episode', flush=True)
        world, guard, specs, actors, tm = prefix.setup(client, 'Town02', args.tm_port, 0)
        print('Source episode prepared', flush=True)
        source_episode, weather = world.id, common.get_weather(world)
        source_props, identity = fixed_props.canonical(guard['records']), common.fingerprint('Town02')
        attributes = {name: dict(actor.attributes) for name, actor in actors.items()}
        planned = build_journal(world, specs, close_following=True)
        catalog, _ = lifecycle.validate_journal(planned)
        source_initial_ids = {name: actors[name].id for name in planned['initial']}
        reset_provider(world, actors)
        CarlaDataProvider._map = world.get_map()
        board = py_trees.blackboard.Blackboard()
        board.__dict__.pop('ScenarioTimeout_feedback_controlled_timeout', None)
        GameTime.restart()
        recorder = mutation.MutationRecorder(world)
        coordinator, trigger_adapter, trigger_backend, emitted, candidates = None, None, None, [], []
        if args.synthetic_prefix_trigger:
            from scripts.probe_feedback_checkpoint import SyntheticLaneEvent
            trigger_backend = ControlledRootJournalBuffer(world, args.trigger_lookback_seconds)
            coordinator = CheckpointEvents(world, trigger_backend, {}, emitted.append)
            trigger_adapter = CarlaTriggerAdapter(str(args.output_dir / 'synthetic_triggers.jsonl'))
            trigger_adapter.reset({'synthetic': True, 'scope': 'controlled root journal evidence'})
            trigger_adapter.on_trigger = coordinator.trigger
        history = [{'brake': 1.0} for _ in range(40)] + [{'throttle': .4} for _ in range(20)]
        planned['frames'] += [{'events': [], 'control': action} for action in history[len(planned['frames']):]]
        for frame, action in zip(planned['frames'], history):
            frame['control'] = action
        frames, root, start_evidence, root_observations = [], None, None, []
        criterion_route = 'feedback_controlled_scenario_active'
        for index, control in enumerate(history):
            print('Source prefix tick {}'.format(index + 1), flush=True)
            recorder.begin_tick(control)
            before_actors = dict(actors)
            lifecycle.apply_events(world, actors, tm, args.tm_port, catalog, planned['tm_config'],
                                   planned['frames'][index]['events'], recorder.invoke)
            sync_provider_actors(before_actors, actors)
            for name, actor in actors.items():
                attributes.setdefault(name, dict(actor.attributes))
            if root is not None:
                active = {name: actors[name] for name in lifecycle.active_traffic(actors, catalog)}
                road._tm.actors = actors
                road._road_dict['probe-lane'].actors = list(active.values())
                road._actors_speed_perc = {actor: road._actors_speed_perc.get(actor, 50.) for actor in active.values()}
                if list(background_node.actors.items()) != list(active.items()):
                    background_node.replace_actors(active)
                root.tick_once()
            recorder.apply_control_and_tick(client, actors['expert'])
            CarlaDataProvider.on_carla_tick()
            GameTime.on_carla_tick(world.get_snapshot().timestamp)
            if GameTime.get_frame() != world.get_snapshot().frame:
                raise RuntimeError('GameTime frame does not match the sampled world frame')
            if index == 0:
                distance = DriveDistance(actors['expert'], 5.0)
                timeout = ScenarioTimeout(4.12, 'feedback_controlled_timeout')
                parallel = py_trees.composites.Parallel('controlled', policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ONE)
                parallel.add_children([distance, timeout])
                sequence = build_scenario_sequence(parallel, criterion_route)
                route = make_route(world, actors['expert'])
                names = [criterion_route, 'feedback_reconstructed_trigger_b', 'feedback_reconstructed_trigger_c']
                registry = [(name, route[position][0].location) for name, position in zip(names, (0, 2, 4))]
                for name in names[1:]:
                    board.set(name, False)
                triggerer = ScenarioTriggerer(actors['expert'], route, list(registry), 1.5)
                validate_triggerer_environment(triggerer, board)
                criterion = ScenarioTimeoutTest(actors['expert'], 'feedback_controlled_timeout')
                background_node = ControlledLifecycleRoad()
                root = build_controlled_route_root(triggerer, sequence, criterion, criterion_route, background_node)
                criterion_tree = root.children[1].children[1]
                before = board.get(criterion_route)
                root.tick_once()  # Background is still inert; no unrecorded TM call occurs.
                start_evidence = {'frame': world.get_snapshot().frame, 'flag_before': before,
                    'flag_after': board.get(criterion_route), 'triggerer_status': triggerer.status.name,
                    'triggered_scenarios': list(triggerer._triggered_scenarios),
                    'sequence_status': sequence.status.name, 'start_waiter_status': sequence.children[0].status.name}
                if before is not False or board.get(criterion_route) is not True or criterion_route not in triggerer._triggered_scenarios:
                    raise RuntimeError('triggerer did not start the controlled scenario')
                road = configure_road(world, actors['expert'], actors['traffic'], tm)
                road._tm = RecordedTrafficManager(recorder, tm, actors)
                background_node.attach(road, {'traffic': actors['traffic']})
                if args.record_policy_route:
                    from scripts.probe_vad_checkpoint_source import route_for_ego
                    route_frame = world.get_snapshot().frame
                    gps_route, world_route = route_for_ego(world, actors['expert'])
                    policy_route = make_policy_route(serialize_dense_route(gps_route, world_route))
                    if world.get_snapshot().frame != route_frame:
                        raise RuntimeError('world advanced during policy route construction')
            root_observations.append({'tick': index + 1, 'root_status': root.status.name,
                                      'background': copy.deepcopy(background_node.last)})
            frames.append(sample(world, actors, catalog))
            if args.record_cameras and index + 1 == camera_plan()['spawn_after_tick']:
                source_cameras = ControlledCameraCapture(world, actors['expert'], carla, args.output_dir / 'source_cameras',
                                                         camera_configs=camera_plan()['configs'])
            if args.record_navigation and index + 1 == source_navigation_plan['spawn_after_tick']:
                source_nav = ControlledNavigationCapture(world, actors['expert'], carla, source_navigation_plan['config'])
            if args.record_cameras and index + 1 >= camera_plan()['first_capture_tick']:
                source_cameras.observe(world.get_snapshot(), 'prefix')
            if args.record_navigation and index + 1 >= source_navigation_plan['first_capture_tick']:
                source_nav.observe(world.get_snapshot(), 'prefix')
            if coordinator is not None:
                if index in (20, 30, 40, 50):
                    partial_trace = recorder.export()
                    partial_journal = project_lifecycle_speed(partial_trace, planned['actors'], planned['initial'],
                        source_initial_ids, planned['tm_config'], args.tm_port, mutation.derive_controlled_journal)
                    snapshot = world.get_snapshot()
                    boundary_state = {'sample': frames[-1], 'root_snapshots': capture_semantic_root_snapshots(
                        root, triggerer, distance, timeout, parallel, sequence, board, criterion_route)}
                    bootstrap = make_bootstrap(map_name='Town02', tm_seed=0, weather=weather, fixed_props=source_props,
                        identity=identity, actor_attributes=attributes, route=route, registry=registry)
                    candidate = trigger_backend.add(make_root_journal_candidate(episode_id=world.id,
                        frame=snapshot.frame, elapsed_seconds=snapshot.timestamp.elapsed_seconds,
                        journal=partial_journal, root_observations=root_observations, boundary_state=boundary_state,
                        bootstrap=bootstrap))
                    candidates.append({'tick': index + 1, 'frame': candidate.frame, 'sha256': candidate.sha256})
                coordinator.observe(control)
                if index == 54:
                    snapshot = world.get_snapshot()
                    trigger_adapter.benchmark_event(SyntheticLaneEvent(), 'updated', snapshot.frame,
                                                    snapshot.timestamp.elapsed_seconds)
        if coordinator is not None:
            coordinator.close()
            if len(emitted) != 1 or emitted[0].get('_checkpoint', {}).get('status') != 'captured':
                raise RuntimeError('synthetic trigger did not select a root journal candidate')
            event = emitted[0]
            selected = event.pop('_checkpoint')
            selected_bytes = selected.pop('recipe_bytes')
            if hashlib.sha256(selected_bytes).hexdigest() != selected['sha256']:
                raise RuntimeError('selected root journal candidate hash differs')
            candidate = json.loads(selected_bytes)
            matching = [item for item in candidates if item['frame'] == selected['frame'] and item['sha256'] == selected['sha256']]
            if len(matching) != 1 or len(candidate['journal']['frames']) != matching[0]['tick']:
                raise RuntimeError('selected root journal candidate does not match recorded candidates')
            selected['status'] = 'selected'
            event['_controlled_journal_candidate'] = selected
            common.atomic_create(args.output_dir / 'selected_root_journal_candidate.json', candidate)
            common.atomic_create(args.output_dir / 'synthetic_trigger_selection.json', event)
            selected_candidate = candidate
            report.update(trigger_scope='synthetic callback selects controlled journal evidence, not a simulator checkpoint',
                          trigger_frame=event['frame'], trigger_selected_frame=selected['frame'],
                          trigger_selected_tick=matching[0]['tick'], trigger_requested_before_seconds=args.trigger_lookback_seconds,
                          trigger_actual_before_seconds=selected['actual_before_seconds'], trigger_candidates=candidates,
                          trigger_candidate_used_for_replay=False)
        trace = recorder.export()
        print('Capturing controlled root boundary', flush=True)
        journal = project_lifecycle_speed(trace, planned['actors'], planned['initial'], source_initial_ids,
                                          planned['tm_config'], args.tm_port, mutation.derive_controlled_journal)
        common.atomic_create(args.output_dir / 'source_observations.json', trace)
        common.atomic_create(args.output_dir / 'projected_journal.json', journal)
        evidence_summary = validate_root_lifecycle_evidence(journal, root_observations)
        common.atomic_create(args.output_dir / 'source_root_observations.json', {'observations': root_observations,
                                                                               'summary': evidence_summary})
        report['source_root_evidence'] = evidence_summary
        if len(journal['frames']) != 60 or sum(len(frame['events']) for frame in journal['frames']) != 2:
            raise RuntimeError('expected 60 controlled ticks and two lifecycle events')
        source_ids = {name: actor.id for name, actor in actors.items()}
        lifecycle_snapshot = capture_running_triggerer(triggerer, board)
        distance_snapshot = capture_drive_distance(distance)
        timeout_snapshot = capture_scenario_timeout(timeout, board)
        parallel_snapshot = capture_running_parallel(parallel)
        sequence_snapshot = capture_scenario_sequence(sequence, board, criterion_route)
        criterion_snapshot = capture_timeout_criterion(criterion_tree, board, criterion_route)
        root_snapshot = capture_controlled_route_root(root, board, criterion_route)
        cache = json.loads(json.dumps(capture_provider_cache(CarlaDataProvider, list(source_ids.values())), allow_nan=False))
        location = CarlaDataProvider.get_location(actors['traffic_new'])
        background_snapshot = json.loads(json.dumps({'lifecycle': capture_lifecycle_road(background_node),
            'membership': capture_road_membership(road),
            'inputs': capture_road_speed_inputs(road, actors['traffic_new'], location, 1.0,
                                                CarlaDataProvider.get_velocity(actors['expert']))}, allow_nan=False))
        if distance_snapshot['accumulated_distance'] <= 1e-6:
            raise RuntimeError('controlled prefix did not move the distance-condition actor')
        road._tm = LifecycleTrafficManagerSink(tm, actors['traffic_new'])
        continuation_actors = {'expert': actors['expert'], 'traffic': actors['traffic_new']}
        source_continuation_controls = []
        original = continuation(client, world, continuation_actors, triggerer, board, args.suffix_frames,
            distance, parallel, timeout, criterion_tree, criterion, criterion_route, sequence,
            True, root, background_node, root_before_step=True,
            after_tick=(lambda snapshot: observe_controlled_sensors(snapshot, 'continuation', source_cameras, source_nav))
                       if source_cameras or source_nav else None,
            observe_ego_control=(lambda before, after, requested, observed: source_continuation_controls.append(
                observe_control(before, after, requested, observed))) if args.replay_selected_boundary else None)
        if source_cameras is not None:
            source_manifest = source_cameras.finish()
            source_cameras = None
            report['source_camera_frames'] = len(source_manifest['frames'])
        if source_nav is not None:
            source_navigation = source_nav.finish(args.output_dir / 'source_navigation.json')
            source_nav = None
            report['source_navigation_frames'] = len(source_navigation['frames'])
        if args.replay_selected_boundary:
            control_summary = summarize_control_observations(source_continuation_controls)
            if control_summary['mismatched_ticks']:
                raise RuntimeError('source continuation control observation differs')
            common.atomic_create(args.output_dir / 'source_continuation_controls.json',
                                 {'scope': 'controlled next-frame ego control observations',
                                  'observations': source_continuation_controls, 'summary': control_summary})
            report['source_continuation_control_observations'] = control_summary
            saved_candidate = validate_root_journal_candidate(json.loads(
                (args.output_dir / 'selected_root_journal_candidate.json').read_text()))
            final_state = {'source_episode': source_episode, 'source_actor_ids': source_ids,
                'start_evidence': start_evidence, 'triggerer': lifecycle_snapshot, 'distance': distance_snapshot,
                'timeout': timeout_snapshot, 'parallel': parallel_snapshot, 'sequence': sequence_snapshot,
                'criterion': criterion_snapshot, 'root': root_snapshot, 'provider_cache': cache,
                'background': background_snapshot}
            bundle_payload = {'candidate': saved_candidate, 'full_journal': journal, 'prefix_samples': frames,
                'root_observations': root_observations, 'continuation': original, 'final_state': final_state,
                'tree_spec': TREE_SPEC, 'trigger_frame': report['trigger_frame'],
                'source_continuation_controls': source_continuation_controls}
            if args.record_cameras:
                bundle_payload['camera_plan'] = camera_plan()
            if args.record_policy_route:
                bundle_payload['policy_route'] = policy_route
            if args.record_navigation:
                bundle_payload.update(navigation_plan=source_navigation_plan, source_navigation=source_navigation)
            bundle = make_bundle(bundle_payload)
            common.atomic_create(args.output_dir / 'controlled_root_reconstruction_bundle.json', bundle)
            loaded = validate_bundle(json.loads((args.output_dir / 'controlled_root_reconstruction_bundle.json').read_text()))
            if loaded != bundle:
                raise RuntimeError('saved controlled reconstruction bundle differs from source')
            persisted = loaded['payload']
            tree_camera_plan = persisted.get('camera_plan')
            if bool(tree_camera_plan) != args.record_cameras:
                raise RuntimeError('saved camera plan differs from the requested capture mode')
            tree_navigation_plan = persisted.get('navigation_plan')
            if bool(tree_navigation_plan) != args.record_navigation:
                raise RuntimeError('saved navigation plan differs from the requested capture mode')
            journal, frames, root_observations, original = (persisted['full_journal'], persisted['prefix_samples'],
                                                             persisted['root_observations'], persisted['continuation'])
            final_state, tree_spec = persisted['final_state'], persisted['tree_spec']
            source_episode, source_ids, start_evidence = (final_state['source_episode'], final_state['source_actor_ids'],
                                                          final_state['start_evidence'])
            lifecycle_snapshot, distance_snapshot, timeout_snapshot = (final_state['triggerer'], final_state['distance'],
                                                                        final_state['timeout'])
            parallel_snapshot, sequence_snapshot, criterion_snapshot, root_snapshot = (final_state['parallel'],
                final_state['sequence'], final_state['criterion'], final_state['root'])
            cache, background_snapshot = final_state['provider_cache'], final_state['background']
            report.update(controlled_bundle_reloaded=True, controlled_bundle_sha256=loaded['payload_sha256'],
                          controlled_bundle_scope='controlled evidence and inputs, not a simulator snapshot')
        fixed_props.validate_current(world, guard)
        print('Reconstructing recorded prefix', flush=True)
        prefix.close(tm, actors, args.tm_port, lifecycle.active_traffic(actors, catalog))
        actors, tm = {}, None

        if args.replay_selected_boundary:
            selected_candidate = persisted['candidate']
            selected_tick = len(selected_candidate['journal']['frames'])
            expected_candidate_journal = copy.deepcopy(journal)
            expected_candidate_journal['frames'] = expected_candidate_journal['frames'][:selected_tick]
            if (selected_candidate['schema'] != BOOTSTRAP_SCHEMA or
                    hashlib.sha256(canonical_bytes(selected_candidate)).hexdigest() != selected['sha256'] or
                    selected_candidate['journal'] != expected_candidate_journal or
                    selected_candidate['root_observations'] != root_observations[:selected_tick] or
                    not 1 <= selected_tick < len(journal['frames'])):
                raise RuntimeError('selected candidate does not match the recorded controlled prefix')
            bootstrap = selected_candidate['bootstrap']
            route, registry = restore_route(bootstrap, lambda point: carla.Transform(
                carla.Location(x=point['x'], y=point['y'], z=point['z']),
                carla.Rotation(pitch=point['pitch'], yaw=point['yaw'], roll=point['roll'])))
            if [name for name, _ in registry] != names:
                raise RuntimeError('saved trigger registry differs from the controlled route')
            weather, source_props, identity, attributes = (bootstrap['weather'], bootstrap['fixed_props'],
                                                          bootstrap['identity'], bootstrap['actor_attributes'])
            planned['actors'], planned['initial'], planned['tm_config'] = (selected_candidate['journal']['actors'],
                selected_candidate['journal']['initial'], selected_candidate['journal']['tm_config'])
            declared = {'actors': planned['actors'], 'initial': planned['initial'], 'tm_config': planned['tm_config'],
                        'frames': [{'events': frame['events'], 'control': frame['control']}
                                   for frame in selected_candidate['journal']['frames']]}
            catalog, _ = lifecycle.validate_journal(declared, bootstrap['map'])
            report.update(selected_bootstrap_reloaded=True, selected_bootstrap_route_points=len(route))
        initial_specs = [spec for spec in planned['actors'] if spec['id'] in planned['initial']]
        initial_config = {label: planned['tm_config'][label] for label in planned['initial'] if label != 'expert'}
        target_map = bootstrap['map'] if args.replay_selected_boundary else 'Town02'
        target_seed = bootstrap['tm_seed'] if args.replay_selected_boundary else 0
        world, guard, _, actors, tm = prefix.setup(client, target_map, args.tm_port, target_seed, initial_specs, weather, initial_config)
        if (world.id == source_episode or fixed_props.canonical(guard['records']) != source_props or
                common.fingerprint(target_map) != identity):
            raise RuntimeError('fresh episode, selected assets, fixed props or actor attributes differ')
        target_initial_ids = {name: actor.id for name, actor in actors.items()}
        target_attributes = {name: dict(actor.attributes) for name, actor in actors.items()}
        reset_provider(world, actors)
        CarlaDataProvider._map = world.get_map()
        replay_recorder = mutation.MutationRecorder(world)
        replay_frames, replay_root_observations = [], []
        live_root = live_sink = None
        if args.replay_selected_boundary:
            replay_plan = selected_candidate['journal']['frames'] + journal['frames'][selected_tick:]
        else:
            selected_tick = None
            replay_plan = journal['frames']
        if args.replay_live_root:
            for key in names + ['ScenarioTimeout_feedback_controlled_timeout', 'AC_SwitchActorBlockedTest']:
                board.__dict__.pop(key, None)
            GameTime.restart()
        for item in replay_plan:
            print('Replay prefix tick {}'.format(len(replay_frames) + 1), flush=True)
            replay_recorder.begin_tick(item['control'])
            before_actors = dict(actors)
            lifecycle.apply_events(world, actors, tm, args.tm_port, catalog, planned['tm_config'],
                                   item['events'], replay_recorder.invoke)
            sync_provider_actors(before_actors, actors)
            for name, actor in actors.items():
                target_attributes.setdefault(name, dict(actor.attributes))
            if args.replay_live_root:
                if live_root is not None:
                    active = {name: actors[name] for name in lifecycle.active_traffic(actors, catalog)}
                    live_sink.actors = actors
                    live_road._road_dict['probe-lane'].actors = list(active.values())
                    live_road._actors_speed_perc = {actor: live_road._actors_speed_perc.get(actor, 50.)
                                                   for actor in active.values()}
                    if list(live_background.actors.items()) != list(active.items()):
                        live_background.replace_actors(active)
                    live_sink.begin_frame(item['speed_updates'])
                    live_root.tick_once()
                    live_sink.finish_frame()
                elif item['speed_updates']:
                    raise RuntimeError('first replay tick must have no background requests')
            else:
                for update in item['speed_updates']:
                    actor, value = actors[update['label']], update['speed']
                    replay_recorder.invoke('set_desired_speed', update['label'], {'actor_id': actor.id, 'speed': value},
                                           lambda: tm.set_desired_speed(actor, value))
            replay_recorder.apply_control_and_tick(client, actors['expert'])
            CarlaDataProvider.on_carla_tick()
            if args.replay_live_root:
                GameTime.on_carla_tick(world.get_snapshot().timestamp)
                if live_root is None:
                    live_distance = DriveDistance(actors['expert'], tree_spec['distance_m'] if args.replay_selected_boundary else 5.0)
                    live_timeout = ScenarioTimeout(tree_spec['timeout_seconds'] if args.replay_selected_boundary else 4.12,
                        tree_spec['scenario_name'] if args.replay_selected_boundary else 'feedback_controlled_timeout')
                    live_parallel = py_trees.composites.Parallel('controlled', policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ONE)
                    live_parallel.add_children([live_distance, live_timeout])
                    live_sequence = build_scenario_sequence(live_parallel, criterion_route)
                    for name in names[1:]:
                        board.set(name, False)
                    live_triggerer = ScenarioTriggerer(actors['expert'], route, list(registry),
                        tree_spec['trigger_distance_m'] if args.replay_selected_boundary else 1.5)
                    validate_triggerer_environment(live_triggerer, board)
                    live_criterion = ScenarioTimeoutTest(actors['expert'], tree_spec['scenario_name']
                                                        if args.replay_selected_boundary else 'feedback_controlled_timeout')
                    live_background = ControlledLifecycleRoad()
                    live_root = build_controlled_route_root(live_triggerer, live_sequence, live_criterion,
                                                            criterion_route, live_background)
                    live_root.tick_once()
                    live_road = configure_road(world, actors['expert'], actors['traffic'], tm)
                    live_sink = ControlledRootReplaySink(replay_recorder, tm, actors)
                    live_road._tm = live_sink
                    live_background.attach(live_road, {'traffic': actors['traffic']})
                replay_root_observations.append({'tick': len(replay_frames) + 1, 'root_status': live_root.status.name,
                                                 'background': copy.deepcopy(live_background.last)})
            replay_frames.append(sample(world, actors, catalog))
            if args.record_cameras and len(replay_frames) == camera_plan()['spawn_after_tick']:
                replay_cameras = ControlledCameraCapture(world, actors['expert'], carla, args.output_dir / 'replay_cameras',
                                                         camera_configs=tree_camera_plan['configs'])
            if args.record_navigation and len(replay_frames) == tree_navigation_plan['spawn_after_tick']:
                replay_nav = ControlledNavigationCapture(world, actors['expert'], carla, tree_navigation_plan['config'])
            if args.record_cameras and len(replay_frames) >= camera_plan()['first_capture_tick']:
                replay_cameras.observe(world.get_snapshot(), 'prefix')
            if args.record_navigation and len(replay_frames) >= tree_navigation_plan['first_capture_tick']:
                replay_nav.observe(world.get_snapshot(), 'prefix')
            if args.replay_selected_boundary and len(replay_frames) == selected_tick:
                target_boundary_frame = world.get_snapshot().frame
                partial_replay = project_lifecycle_speed(replay_recorder.export(), planned['actors'], planned['initial'],
                    target_initial_ids, planned['tm_config'], args.tm_port, mutation.derive_controlled_journal)
                live_boundary = {'sample': replay_frames[-1], 'root_snapshots': capture_semantic_root_snapshots(
                    live_root, live_triggerer, live_distance, live_timeout, live_parallel, live_sequence, board, criterion_route)}
                if (partial_replay != selected_candidate['journal'] or
                        replay_root_observations != selected_candidate['root_observations'] or
                        live_boundary != selected_candidate['boundary_state'] or
                        world.get_snapshot().frame != target_boundary_frame):
                    report['selected_boundary_difference'] = {'source': selected_candidate['boundary_state'], 'replay': live_boundary}
                    raise RuntimeError('reconstructed selected boundary differs from the source')
                report.update(trigger_candidate_used_for_replay=True, selected_boundary_exact=True,
                              selected_boundary_target_frame=target_boundary_frame,
                              selected_boundary_following_recorded_ticks=len(journal['frames']) - selected_tick,
                              selected_boundary_to_trigger_ticks=report['trigger_frame'] - report['trigger_selected_frame'])
                if 'policy_route' in persisted:
                    policy_route = persisted['policy_route']
                    alignment = carla_route_alignment(policy_route, actors['expert'].get_transform(), carla)
                    if world.get_snapshot().frame != target_boundary_frame:
                        raise RuntimeError('world advanced during policy route validation')
                    common.atomic_create(args.output_dir / 'policy_route.json', policy_route['points'])
                    report.update(policy_route_scope=policy_route['scope'], policy_route_points=len(policy_route['points']),
                                  policy_route_alignment=alignment)
                if args.record_navigation:
                    source_index = selected_tick - tree_navigation_plan['first_capture_tick']
                    validate_boundary_navigation(persisted['source_navigation']['frames'][source_index],
                                                 replay_nav.rows[-1], target_boundary_frame)
                    report['selected_boundary_navigation_exact'] = True
        replay_trace = replay_recorder.export()
        common.atomic_create(args.output_dir / 'replay_observations.json', replay_trace)
        replay_journal = project_lifecycle_speed(replay_trace, planned['actors'], planned['initial'], target_initial_ids,
                                                  planned['tm_config'], args.tm_port, mutation.derive_controlled_journal)
        if replay_journal != journal or target_attributes != attributes:
            raise RuntimeError('replayed operations do not match projected journal')
        if args.replay_live_root:
            replay_evidence = validate_root_lifecycle_evidence(journal, replay_root_observations)
            common.atomic_create(args.output_dir / 'replay_root_observations.json', {
                'observations': replay_root_observations, 'summary': replay_evidence})
            if replay_root_observations != root_observations:
                raise RuntimeError('live root prefix observations differ')
            live_snapshots = {'triggerer': capture_running_triggerer(live_triggerer, board),
                'distance': capture_drive_distance(live_distance),
                'timeout': capture_scenario_timeout(live_timeout, board),
                'parallel': capture_running_parallel(live_parallel),
                'sequence': capture_scenario_sequence(live_sequence, board, criterion_route),
                'criterion': capture_timeout_criterion(live_root.children[1].children[1], board, criterion_route),
                'root': capture_controlled_route_root(live_root, board, criterion_route)}
            expected_snapshots = {'triggerer': lifecycle_snapshot, 'distance': distance_snapshot, 'timeout': copy.deepcopy(timeout_snapshot),
                'parallel': parallel_snapshot, 'sequence': sequence_snapshot, 'criterion': criterion_snapshot,
                'root': root_snapshot}
            # Absolute clock origins may differ between episodes; elapsed time
            # and the other timeout fields are the controlled semantics.
            del live_snapshots['timeout']['source_game_time']
            del expected_snapshots['timeout']['source_game_time']
            if live_snapshots != expected_snapshots:
                report['live_root_snapshot_difference'] = {'source': expected_snapshots, 'replay': live_snapshots}
                raise RuntimeError('live root boundary snapshots differ')
            report.update(live_root_prefix_exact=True, live_root_boundary_snapshots_exact=True,
                          replay_root_evidence=replay_evidence)
        mismatch = next((i + 1 for i, (a, b) in enumerate(zip(frames, replay_frames)) if a != b), None)
        report['prefix_first_difference'] = mismatch
        if mismatch is not None:
            report.update(first_prefix_source=frames[mismatch - 1], first_prefix_reconstructed=replay_frames[mismatch - 1])
            raise RuntimeError('recorded prefix observations differ')

        target_ids = {name: actor.id for name, actor in actors.items()}
        if args.continue_live_root:
            # Preserve the replayed tree, provider cache and clock; only switch
            # from a journal-checking sink to the ordinary live TM sink.
            target_triggerer, target_distance, target_timeout = live_triggerer, live_distance, live_timeout
            target_parallel, target_sequence, target_criterion = live_parallel, live_sequence, live_criterion
            target_root, target_background, target_road = live_root, live_background, live_road
            target_criterion_tree = live_root.children[1].children[1]
            target_clock = GameTime.get_time()
            target_road._tm = LifecycleTrafficManagerSink(tm, actors['traffic_new'])
        else:
            mapping = {source_ids[name]: actors[name] for name in source_ids}
            restore_provider_cache(CarlaDataProvider, cache, mapping, carla)
            target_triggerer = ScenarioTriggerer(actors['expert'], route, list(registry), 1.5)
            restore_running_triggerer(target_triggerer, board, lifecycle_snapshot)
            target_distance = DriveDistance(actors['expert'], distance_snapshot['target_distance'])
            restore_drive_distance(target_distance, distance_snapshot, carla.Location)
            GameTime.restart()
            GameTime.on_carla_tick(world.get_snapshot().timestamp)
            target_clock = GameTime.get_time()
            target_timeout = ScenarioTimeout(timeout_snapshot['duration'], timeout_snapshot['scenario_name'])
            restore_scenario_timeout(target_timeout, board, timeout_snapshot)
            target_parallel = py_trees.composites.Parallel('controlled', policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ONE)
            target_parallel.add_children([target_distance, target_timeout])
            restore_running_parallel(target_parallel, parallel_snapshot)
            target_sequence = build_scenario_sequence(target_parallel, criterion_route)
            target_road, _, _, _ = build_road_speed_probe(background_snapshot['inputs'], BackgroundBehavior, carla, actors['expert'])
            restore_road_membership(target_road, background_snapshot['membership'], mapping)
            target_road._map, target_road._lane_width_threshold, target_road.debug = world.get_map(), 2.25, False
            target_road._tm = LifecycleTrafficManagerSink(tm, actors['traffic_new'])
            target_background = ControlledLifecycleRoad()
            target_background.attach(target_road, {'traffic_new': actors['traffic_new']})
            restore_lifecycle_road(target_background, background_snapshot['lifecycle'])
            target_criterion = ScenarioTimeoutTest(actors['expert'], criterion_snapshot['scenario_name'])
            target_root = build_controlled_route_root(target_triggerer, target_sequence, target_criterion,
                                                       criterion_route, target_background)
            target_criterion_tree = target_root.children[1].children[1]
            restore_timeout_criterion(target_criterion_tree, board, criterion_snapshot)
            restore_scenario_sequence(target_sequence, board, sequence_snapshot)
            restore_controlled_route_root(target_root, board, root_snapshot)
            if capture_running_triggerer(target_triggerer, board) != lifecycle_snapshot:
                raise RuntimeError('triggerer differs after restoring target root')
        continuation_actors = {'expert': actors['expert'], 'traffic': actors['traffic_new']}
        reconstructed = continuation(client, world, continuation_actors, target_triggerer, board, args.suffix_frames,
            target_distance, target_parallel, target_timeout, target_criterion_tree, target_criterion,
            criterion_route, target_sequence, True, target_root, target_background, root_before_step=True,
            after_tick=(lambda snapshot: observe_controlled_sensors(snapshot, 'continuation', replay_cameras, replay_nav))
                       if replay_cameras or replay_nav else None)
        if replay_cameras is not None:
            replay_manifest = replay_cameras.finish()
            replay_cameras = None
            report['replay_camera_frames'] = len(replay_manifest['frames'])
        if replay_nav is not None:
            replay_navigation = replay_nav.finish(args.output_dir / 'replay_navigation.json')
            replay_nav = None
            report['replay_navigation_frames'] = len(replay_navigation['frames'])
        summary = summarize_continuations(original, reconstructed, names)
        del summary['completed_first_scenario_remained_inactive']
        summary.update(summarize_linked_start(original, reconstructed, criterion_route))
        summary.update(summarize_drive_distance(original, reconstructed))
        summary.update(summarize_scenario_timeout(original, reconstructed))
        summary.update(summarize_timeout_criterion(original, reconstructed))
        summary.update(summarize_scenario_sequence(original, reconstructed))
        summary.update(summarize_route_root(original, reconstructed))
        source_road = [row['background_road'] for row in original]
        reconstructed_road = [row['background_road'] for row in reconstructed]
        summary['background_road_exact'] = source_road == reconstructed_road
        if args.continue_live_root:
            report.update(summary=summary, source=original, reconstructed=reconstructed)
            require_matching_continuation(summary, args.suffix_frames)
            report['live_root_continuation_exact'] = True
        report.update(source_actor_ids=source_ids, reconstructed_actor_ids=target_ids,
            scenario_start_evidence=start_evidence, triggerer_lifecycle_snapshot=lifecycle_snapshot,
            drive_distance_snapshot=distance_snapshot, scenario_timeout_snapshot=timeout_snapshot,
            controlled_parallel_snapshot=parallel_snapshot, scenario_sequence_snapshot=sequence_snapshot,
            timeout_criterion_snapshot=criterion_snapshot, controlled_route_root_snapshot=root_snapshot,
            controlled_background_road_snapshot=background_snapshot, continuation_game_time_at_boundary=target_clock,
            prefix_ticks=len(journal['frames']),
            lifecycle_operations=sum(len(frame['events']) for frame in journal['frames']),
            speed_operations=sum(len(frame['speed_updates']) for frame in journal['frames']),
            source_prefix=frames, reconstructed_prefix=replay_frames,
            source=original, reconstructed=reconstructed, summary=summary)
        if not args.continue_live_root:
            report['restored_game_time_at_boundary'] = target_clock
        print(json.dumps({key: report[key] for key in ('prefix_ticks', 'speed_operations', 'prefix_first_difference', 'summary')}, indent=2))
    except Exception as exc:
        report['failure'] = {'type': type(exc).__name__, 'message': str(exc)}
        raise
    finally:
        try:
            if source_cameras is not None:
                source_cameras.close()
            if replay_cameras is not None:
                replay_cameras.close()
            if source_nav is not None:
                source_nav.close()
            if replay_nav is not None:
                replay_nav.close()
            prefix.close(tm, actors, args.tm_port,
                         lifecycle.active_traffic(actors, catalog) if actors and catalog else None)
            client.get_world().apply_settings(original_settings)
        finally:
            common.atomic_create(args.output_dir / 'report.json', report)


if __name__ == '__main__':
    main()
