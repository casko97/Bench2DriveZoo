#!/usr/bin/env python3
"""Compare a moving ScenarioTriggerer across a reactive-prefix reconstruction."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla
import py_trees
import checkpoint_fixed_props as fixed_props
import checkpoint_live_vehicles as live
import checkpoint_scenario_bundle as common
import checkpoint_tm_prefix_reconstruction as prefix
from checkpoint_tm_reactive_probe import record_step
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from srunner.scenariomanager.scenarioatomics.atomic_behaviors import ScenarioTriggerer
from srunner.scenariomanager.scenarioatomics.atomic_behaviors import ScenarioTimeout
from srunner.scenariomanager.scenarioatomics.atomic_criteria import ScenarioTimeoutTest
from srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions import DriveDistance, WaitForBlackboardVariable
from srunner.scenariomanager.timer import GameTime
from srunner.scenarios.background_activity import BackgroundBehavior
from feedback_pipeline.background_road_membership_probe import capture_road_membership, restore_road_membership
from feedback_pipeline.background_road_speed_probe import capture_road_speed_inputs, build_road_speed_probe
from feedback_pipeline.controlled_background_road import (ControlledBackgroundRoad, capture_background_lifecycle,
                                                           restore_background_lifecycle)
from feedback_pipeline.controlled_route_root import (build_controlled_route_root, capture_controlled_route_root,
                                                     restore_controlled_route_root)
from feedback_pipeline.controlled_scenario_parallel import capture_running_parallel, restore_running_parallel
from feedback_pipeline.controlled_scenario_sequence import (build_scenario_sequence, capture_scenario_sequence,
                                                               restore_scenario_sequence)
from feedback_pipeline.drive_distance_checkpoint import capture_drive_distance, restore_drive_distance
from feedback_pipeline.scenario_timeout_checkpoint import capture_scenario_timeout, restore_scenario_timeout
from feedback_pipeline.scenario_timeout_criterion import capture_timeout_criterion, restore_timeout_criterion
from feedback_pipeline.running_scenario_triggerer import (capture_running_triggerer, restore_running_triggerer,
                                                            validate_triggerer_environment)
from feedback_pipeline.provider_cache_probe import capture_provider_cache, restore_provider_cache
from feedback_pipeline.scenario_triggerer_checkpoint import capture_triggerer, restore_triggerer
from feedback_pipeline.scenario_triggerer_compare import (summarize_continuations, summarize_drive_distance,
    summarize_scenario_timeout, summarize_timeout_criterion, summarize_scenario_sequence, summarize_linked_start,
    summarize_route_root, summarize_background_road)
from scripts.probe_reactive_tm_road_reconstruction import (reset_provider, provider_by_label, configure_road,
                                                            TrafficManagerSink)


def make_route(world, actor):
    waypoint = world.get_map().get_waypoint(CarlaDataProvider.get_location(actor))
    if waypoint is None:
        raise RuntimeError('expert waypoint unavailable')
    waypoints = [waypoint]
    for _ in range(12):
        options = waypoints[-1].next(1.0)
        if not options:
            raise RuntimeError('route ended during controlled setup')
        same = [w for w in options if w.road_id == waypoints[-1].road_id and w.lane_id == waypoints[-1].lane_id]
        waypoints.append((same or options)[0])
    return [(waypoint.transform, None) for waypoint in waypoints]


def make_criterion_tree(actor, scenario_name, route_variable):
    criterion = ScenarioTimeoutTest(actor, scenario_name)
    waiter = WaitForBlackboardVariable(route_variable, False)
    tree = py_trees.composites.Parallel('controlled criteria', policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ONE)
    tree.add_children([criterion, waiter])
    return tree, criterion


def continuation(client, world, actors, triggerer, board, count, distance_node=None, condition_tree=None,
                 timeout_node=None, criterion_tree=None, criterion=None, criterion_route=None, scenario_sequence=None,
                 running_triggerer=False, route_root=None, background_node=None, root_before_step=False, after_tick=None,
                 observe_ego_control=None):
    rows = []
    boundary_frame = world.get_snapshot().frame
    for _ in range(count):
        if route_root is not None:
            if root_before_step:
                if route_root.status != py_trees.common.Status.RUNNING:
                    raise RuntimeError('controlled route root stopped before continuation ended')
                route_root.tick_once()
                status, state = str(triggerer.status), capture_triggerer(triggerer, board)
            else:
                status = state = None  # The root ticks the triggerer after the world step below.
        elif running_triggerer:
            triggerer.tick_once()
            status = str(triggerer.status)
        else:
            status = str(triggerer.update())
        if route_root is None:
            state = capture_triggerer(triggerer, board)
        provider = provider_by_label(actors)
        command_frame = world.get_snapshot().frame
        requested = {'throttle': 0.4}
        physics = record_step(client, world, actors, requested)
        if observe_ego_control is not None:
            observed_frame = world.get_snapshot().frame
            applied = actors['expert'].get_control()
            observed = {name: getattr(applied, name) for name in
                        ('throttle', 'steer', 'brake', 'hand_brake', 'reverse', 'manual_gear_shift', 'gear')}
            if world.get_snapshot().frame != observed_frame:
                raise RuntimeError('world advanced during ego control observation')
            observe_ego_control(command_frame, observed_frame, requested, observed)
        CarlaDataProvider.on_carla_tick()
        if timeout_node is not None:
            GameTime.on_carla_tick(world.get_snapshot().timestamp)
            if GameTime.get_frame() != world.get_snapshot().frame:
                raise RuntimeError('GameTime frame does not match the sampled world frame')
        if route_root is not None and not root_before_step:
            if route_root.status != py_trees.common.Status.RUNNING:
                raise RuntimeError('controlled route root stopped before continuation ended')
            route_root.tick_once()
            status = str(triggerer.status)
            state = capture_triggerer(triggerer, board)
        row = {'triggerer_status': status, 'triggerer_state': state,
               'provider': provider, 'physics': physics}
        if distance_node is not None:
            if route_root is not None:
                pass  # The root has already ticked all children in route order.
            elif scenario_sequence is not None and scenario_sequence.status == py_trees.common.Status.RUNNING:
                scenario_sequence.tick_once()
            elif scenario_sequence is None and condition_tree is not None and condition_tree.status == py_trees.common.Status.RUNNING:
                condition_tree.tick_once()
                if criterion_tree is not None and condition_tree.status == py_trees.common.Status.SUCCESS:
                    # The controlled equivalent of the scenario end sequence.
                    board.set(criterion_route, False, overwrite=True)
            elif condition_tree is None and distance_node.status == py_trees.common.Status.RUNNING:
                distance_node.tick_once()
            location = distance_node._location
            row['drive_distance'] = {'status': distance_node.status.name,
                'distance': distance_node._distance,
                'previous_location': [location.x, location.y, location.z] if location is not None else None}
        if scenario_sequence is not None:
            end = scenario_sequence.children[2]
            row['scenario_sequence'] = {'status': scenario_sequence.status.name,
                'current_index': scenario_sequence.current_index,
                'start_status': scenario_sequence.children[0].status.name,
                'behavior_status': condition_tree.status.name, 'end_status': end.status.name,
                'end_index': end.current_index, 'setter_status': end.children[0].status.name,
                'wait_forever_status': end.children[1].status.name, 'route_flag': board.get(criterion_route)}
        if timeout_node is not None:
            timeout_key = 'ScenarioTimeout_' + timeout_node._scenario_name
            row['scenario_timeout'] = {'tree_status': condition_tree.status.name,
                'status': timeout_node.status.name, 'elapsed_seconds': GameTime.get_time() - timeout_node._start_time,
                'scenario_timeout': timeout_node._scenario_timeout, 'terminated': timeout_node._terminated,
                'blocked_switch': board.get('AC_SwitchActorBlockedTest'),
                'timeout_flag_present': timeout_key in board.__dict__, 'timeout_flag': board.get(timeout_key)}
        if criterion_tree is not None:
            if route_root is None and criterion_tree.status == py_trees.common.Status.RUNNING:
                criterion_tree.tick_once()
            events = [{'type': event.get_type().name, 'frame': event.get_frame(),
                       'relative_frame': event.get_frame() - boundary_frame,
                       'message': event.get_message(), 'dictionary': event.get_dict()} for event in criterion.events]
            row['timeout_criterion'] = {'tree_status': criterion_tree.status.name,
                'criterion_status': criterion.status.name, 'waiter_status': criterion_tree.children[1].status.name,
                'test_status': criterion.test_status, 'actual_value': criterion.actual_value,
                'route_flag': board.get(criterion_route), 'timeout_flag': board.get('ScenarioTimeout_' + criterion._scenario_name),
                'events': events}
        if route_root is not None:
            behavior, criteria = route_root.children
            row['route_root'] = {'status': route_root.status.name, 'behavior_status': behavior.status.name,
                'criteria_status': criteria.status.name, 'criteria_index': criteria.current_index,
                'criteria_start_status': criteria.children[0].status.name,
                'idle_status': criteria.children[2].status.name, 'triggerer_status': triggerer.status.name}
            if background_node is not None:
                row['route_root']['background_status'] = background_node.status.name
                if background_node.last is None:
                    raise RuntimeError('background road adapter did not produce an observation')
                row['background_road'] = dict(background_node.last)
        rows.append(row)
        if after_tick is not None:
            after_tick(world.get_snapshot())
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--tm-port', type=int, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    parser.add_argument('--suffix-frames', type=int, default=80)
    parser.add_argument('--drive-distance', action='store_true',
                        help='also restore a running DriveDistance node with a moving prefix')
    parser.add_argument('--scenario-timeout', action='store_true',
                        help='also restore a running timeout and two-child parallel tree')
    parser.add_argument('--timeout-criterion', action='store_true',
                        help='also restore a running event-free timeout criterion subtree')
    parser.add_argument('--scenario-end', action='store_true',
                        help='use the actual BasicScenario trigger and end sequence')
    parser.add_argument('--trigger-scenario-start', action='store_true',
                        help='start the controlled scenario through a running ScenarioTriggerer during the prefix')
    parser.add_argument('--route-root', action='store_true',
                        help='tick triggerer, scenario and criteria through a controlled route root')
    parser.add_argument('--background-road', action='store_true',
                        help='add a restricted background road-speed adapter to the controlled root')
    args = parser.parse_args()
    if not 1 <= args.suffix_frames <= 100:
        raise ValueError('suffix frames must be between 1 and 100')
    if args.scenario_timeout and not args.drive_distance:
        raise ValueError('scenario timeout requires --drive-distance')
    if args.timeout_criterion and not args.scenario_timeout:
        raise ValueError('timeout criterion requires --scenario-timeout')
    if args.scenario_end and not args.timeout_criterion:
        raise ValueError('scenario end requires --timeout-criterion')
    if args.trigger_scenario_start and not args.scenario_end:
        raise ValueError('triggered scenario start requires --scenario-end')
    if args.route_root and not args.trigger_scenario_start:
        raise ValueError('controlled route root requires --trigger-scenario-start')
    if args.background_road and not args.route_root:
        raise ValueError('background road adapter requires --route-root')
    args.output_dir.mkdir(parents=True, exist_ok=False)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    original_settings = client.get_world().get_settings()
    actors, tm = {}, None
    report = {'scope': 'controlled reactive prefix and ScenarioTriggerer; not a benchmark checkpoint',
              'failure': None, 'limitations': ['declared initialization and manually controlled prefix',
                  'manual route and trigger registry reused across both episodes',
                  ('shared global blackboard and controlled partial root tree' if args.route_root else
                   'shared global blackboard and individually ticked triggerer, not a restored root tree'),
                  'no full ScenarioRunner tree, worker, sensors, VAD/PDM or collision validation',
                  'backend boundary checks sampled state, not all hidden simulator or TM state']}
    if args.timeout_criterion:
        report['limitations'].append('only an event-free criterion with initial test state is supported')
        if not args.scenario_end:
            report['limitations'].append('scenario end flag is set by the probe, not a restored scenario end sequence')
        else:
            report['limitations'].append('BasicScenario trigger and end wrap a manually assembled behavior, not a full scenario')
    if args.background_road:
        report['limitations'].extend(['background adapter is inert during prefix and uses synthetic road membership',
                                      'only two BackgroundBehavior road-speed methods run; not its full update'])
    try:
        world, guard, specs, actors, tm = prefix.setup(client, 'Town02', args.tm_port, 17)
        initial_weather = common.get_weather(world)
        source_distance = source_timeout = source_tree = source_sequence = None
        source_criterion_tree = source_criterion = None
        source_root = source_background_node = None
        source = route = registry = names = None
        start_evidence = None
        criterion_route = 'feedback_controlled_scenario_active'
        board = py_trees.blackboard.Blackboard()
        if args.scenario_timeout:
            GameTime.restart()
            board.__dict__.pop('ScenarioTimeout_feedback_controlled_timeout', None)
        if args.timeout_criterion and not args.trigger_scenario_start:
            board.set(criterion_route, True, overwrite=True)
        if args.drive_distance:
            reset_provider(world, actors)
            CarlaDataProvider._map = world.get_map()
        history = ([{'brake': 1.0} for _ in range(40)] + [{'throttle': 0.4} for _ in range(20)]
                   if args.drive_distance else [{'brake': 1.0} for _ in range(60)])
        for action in history:
            record_step(client, world, actors, action)
            if args.drive_distance:
                CarlaDataProvider.on_carla_tick()
                if args.scenario_timeout:
                    GameTime.on_carla_tick(world.get_snapshot().timestamp)
                # The actor's initial proxy location can be stale until the
                # first tick. Start the condition only after the cache refresh.
                if source_distance is None:
                    source_distance = DriveDistance(actors['expert'], 5.0)
                    if args.scenario_timeout:
                        source_timeout = ScenarioTimeout(4.12, 'feedback_controlled_timeout')
                        source_tree = py_trees.composites.Parallel(
                            'controlled', policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ONE)
                        source_tree.add_children([source_distance, source_timeout])
                        if args.scenario_end:
                            source_sequence = build_scenario_sequence(source_tree, criterion_route)
                            if not args.trigger_scenario_start:
                                # The actual trigger builder initializes this key to False.
                                board.set(criterion_route, True, overwrite=True)
                        if args.timeout_criterion:
                            if args.route_root:
                                source_criterion = ScenarioTimeoutTest(actors['expert'], 'feedback_controlled_timeout')
                            if args.background_road:
                                source_background_node = ControlledBackgroundRoad()
                            else:
                                source_criterion_tree, source_criterion = make_criterion_tree(
                                    actors['expert'], 'feedback_controlled_timeout', criterion_route)
                if args.trigger_scenario_start:
                    if source is None:
                        route = make_route(world, actors['expert'])
                        names = [criterion_route, 'feedback_reconstructed_trigger_b', 'feedback_reconstructed_trigger_c']
                        registry = [(name, route[index][0].location) for name, index in zip(names, (0, 2, 4))]
                        for name in names[1:]:
                            board.set(name, False)
                        source = ScenarioTriggerer(actors['expert'], route, list(registry), 1.5)
                        validate_triggerer_environment(source, board)
                        if args.route_root:
                            source_root = build_controlled_route_root(source, source_sequence, source_criterion,
                                                                      criterion_route, source_background_node)
                            source_criterion_tree = source_root.children[1].children[1]
                    before = board.get(criterion_route)
                    (source_root if source_root is not None else source).tick_once()
                    if start_evidence is None:
                        start_evidence = {'frame': world.get_snapshot().frame, 'flag_before': before,
                            'flag_after': board.get(criterion_route), 'triggerer_status': source.status.name,
                            'triggered_scenarios': list(source._triggered_scenarios)}
                        if before is not False or start_evidence['flag_after'] is not True or criterion_route not in source._triggered_scenarios:
                            raise RuntimeError('triggerer did not start the controlled scenario')
                if source_root is not None:
                    if start_evidence is not None and 'sequence_status' not in start_evidence:
                        start_evidence['sequence_status'] = source_sequence.status.name
                        start_evidence['start_waiter_status'] = source_sequence.children[0].status.name
                elif source_tree is not None:
                    (source_sequence if source_sequence is not None else source_tree).tick_once()
                    if source_criterion_tree is not None:
                        source_criterion_tree.tick_once()
                    if start_evidence is not None and 'sequence_status' not in start_evidence:
                        start_evidence['sequence_status'] = source_sequence.status.name
                        start_evidence['start_waiter_status'] = source_sequence.children[0].status.name
                else:
                    source_distance.tick_once()
        reset_provider(world, actors)
        CarlaDataProvider._map = world.get_map()
        CarlaDataProvider.on_carla_tick()
        source_ids = {name: actor.id for name, actor in actors.items()}
        lifecycle_snapshot = None
        if args.trigger_scenario_start:
            if source is None or board.get(criterion_route) is not True or criterion_route not in source._triggered_scenarios:
                raise RuntimeError('controlled scenario is not active at the boundary')
            lifecycle_snapshot = capture_running_triggerer(source, board)
            triggerer_snapshot = lifecycle_snapshot['triggerer']
        else:
            route = make_route(world, actors['expert'])
            names = ['feedback_reconstructed_trigger_a', 'feedback_reconstructed_trigger_b',
                     'feedback_reconstructed_trigger_c']
            registry = [(name, route[index][0].location) for name, index in zip(names, (0, 2, 4))]
            for name in names:
                board.set(name, False)
            source = ScenarioTriggerer(actors['expert'], route, list(registry), 1.5)
            source.update()
            if source._triggered_scenarios != [names[0]]:
                raise RuntimeError('controlled boundary did not trigger only the first scenario')
            board.set(names[0], False)
            triggerer_snapshot = capture_triggerer(source, board)
        if source_distance is not None:
            report['prefix_distance_observation'] = {'status': source_distance.status.name,
                'distance': source_distance._distance, 'target_distance': source_distance._target_distance}
        distance_snapshot = capture_drive_distance(source_distance) if source_distance is not None else None
        timeout_snapshot = capture_scenario_timeout(source_timeout, board) if source_timeout is not None else None
        parallel_snapshot = capture_running_parallel(source_tree) if source_tree is not None else None
        criterion_snapshot = (capture_timeout_criterion(source_criterion_tree, board, criterion_route)
                              if source_criterion_tree is not None else None)
        sequence_snapshot = (capture_scenario_sequence(source_sequence, board, criterion_route)
                             if source_sequence is not None else None)
        route_root_snapshot = (capture_controlled_route_root(source_root, board, criterion_route)
                               if source_root is not None and source_background_node is None else None)
        if distance_snapshot is not None and distance_snapshot['accumulated_distance'] <= 1e-6:
            raise RuntimeError('DriveDistance prefix did not produce movement')
        cache = json.loads(json.dumps(capture_provider_cache(CarlaDataProvider, list(source_ids.values())), allow_nan=False))
        background_snapshot = None
        if source_background_node is not None:
            road = configure_road(world, actors['expert'], actors['traffic'], tm)
            source_background_node.attach(road, actors['traffic'])
            location = CarlaDataProvider.get_location(actors['traffic'])
            background_snapshot = json.loads(json.dumps({'lifecycle': capture_background_lifecycle(source_background_node),
                'membership': capture_road_membership(road),
                'inputs': capture_road_speed_inputs(road, actors['traffic'], location, 1.0,
                                                   CarlaDataProvider.get_velocity(actors['expert']))}, allow_nan=False))
            # The root snapshot validates the newly attached background child.
            route_root_snapshot = capture_controlled_route_root(source_root, board, criterion_route)
        frame = world.get_snapshot().frame
        recipe_path = args.output_dir / 'tm_recipe.json'
        live.capture_reactive_traffic(client, world, tm, actors, guard, specs, 17, history, initial_weather, recipe_path)
        if world.get_snapshot().frame != frame:
            raise RuntimeError('world advanced during capture')
        original = continuation(client, world, actors, source, board, args.suffix_frames,
                                source_distance, source_tree, source_timeout,
                                source_criterion_tree, source_criterion, criterion_route, source_sequence,
                                args.trigger_scenario_start, source_root, source_background_node)
        fixed_props.validate_current(world, guard)
        prefix.close(tm, actors, args.tm_port)
        actors, tm = {}, None
        world, actors, tm, _, _ = live.restore_reactive_traffic(client, recipe_path, args.tm_port)
        target_ids = {name: actor.id for name, actor in actors.items()}
        mapping = {source_ids[name]: actors[name] for name in source_ids}
        reset_provider(world, actors)
        CarlaDataProvider._map = world.get_map()
        restore_provider_cache(CarlaDataProvider, cache, mapping, carla)
        target = ScenarioTriggerer(actors['expert'], route, list(registry), 1.5)
        if lifecycle_snapshot is not None:
            restore_running_triggerer(target, board, lifecycle_snapshot)
        else:
            restore_triggerer(target, board, triggerer_snapshot)
        target_distance = None
        if distance_snapshot is not None:
            target_distance = DriveDistance(actors['expert'], distance_snapshot['target_distance'])
            restore_drive_distance(target_distance, distance_snapshot, carla.Location)
        target_tree = target_timeout = target_sequence = None
        target_criterion_tree = target_criterion = target_root = target_background_node = None
        target_game_time = None
        if timeout_snapshot is not None:
            GameTime.restart()
            GameTime.on_carla_tick(world.get_snapshot().timestamp)
            target_game_time = GameTime.get_time()
            target_timeout = ScenarioTimeout(timeout_snapshot['duration'], timeout_snapshot['scenario_name'])
            restore_scenario_timeout(target_timeout, board, timeout_snapshot)
            target_tree = py_trees.composites.Parallel('controlled', policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ONE)
            target_tree.add_children([target_distance, target_timeout])
            restore_running_parallel(target_tree, parallel_snapshot)
            if sequence_snapshot is not None:
                target_sequence = build_scenario_sequence(target_tree, criterion_route)
        if criterion_snapshot is not None:
            if route_root_snapshot is not None:
                target_criterion = ScenarioTimeoutTest(actors['expert'], criterion_snapshot['scenario_name'])
                if background_snapshot is not None:
                    road, _, _, _ = build_road_speed_probe(background_snapshot['inputs'], BackgroundBehavior,
                                                            carla, actors['expert'])
                    restore_road_membership(road, background_snapshot['membership'], mapping)
                    road._map, road._lane_width_threshold, road.debug = world.get_map(), 2.25, False
                    road._tm = TrafficManagerSink(tm, actors['traffic'])
                    target_background_node = ControlledBackgroundRoad()
                    target_background_node.attach(road, actors['traffic'])
                    restore_background_lifecycle(target_background_node, background_snapshot['lifecycle'])
                target_root = build_controlled_route_root(target, target_sequence, target_criterion,
                                                          criterion_route, target_background_node)
                target_criterion_tree = target_root.children[1].children[1]
            else:
                target_criterion_tree, target_criterion = make_criterion_tree(
                    actors['expert'], criterion_snapshot['scenario_name'], criterion_route)
            restore_timeout_criterion(target_criterion_tree, board, criterion_snapshot)
        if sequence_snapshot is not None:
            restore_scenario_sequence(target_sequence, board, sequence_snapshot)
        if route_root_snapshot is not None:
            restore_controlled_route_root(target_root, board, route_root_snapshot)
        if lifecycle_snapshot is not None and capture_running_triggerer(target, board) != lifecycle_snapshot:
            raise RuntimeError('running triggerer differs after restoring the scenario sequence')
        reconstructed = continuation(client, world, actors, target, board, args.suffix_frames,
                                     target_distance, target_tree, target_timeout,
                                     target_criterion_tree, target_criterion, criterion_route, target_sequence,
                                     args.trigger_scenario_start, target_root, target_background_node)
        summary = summarize_continuations(original, reconstructed, names)
        if lifecycle_snapshot is not None:
            # The first scenario is active at the boundary; inactivity is checked after its real end sequence.
            del summary['completed_first_scenario_remained_inactive']
            summary.update(summarize_linked_start(original, reconstructed, criterion_route))
            summary['triggerer_started_scenario_in_prefix'] = bool(start_evidence and
                start_evidence['flag_before'] is False and start_evidence['flag_after'] is True and
                criterion_route in start_evidence['triggered_scenarios'])
        if distance_snapshot is not None:
            summary.update(summarize_drive_distance(original, reconstructed))
        if timeout_snapshot is not None:
            summary.update(summarize_scenario_timeout(original, reconstructed))
        if criterion_snapshot is not None:
            summary.update(summarize_timeout_criterion(original, reconstructed))
        if sequence_snapshot is not None:
            summary.update(summarize_scenario_sequence(original, reconstructed))
        if route_root_snapshot is not None:
            summary.update(summarize_route_root(original, reconstructed))
        if background_snapshot is not None:
            summary.update(summarize_background_road(original, reconstructed))
        report.update(source_actor_ids=source_ids, reconstructed_actor_ids=target_ids,
                      tm_boundary_verified_by_backend=True, triggerer_snapshot=triggerer_snapshot,
                      drive_distance_snapshot=distance_snapshot,
                      scenario_timeout_snapshot=timeout_snapshot, controlled_parallel_snapshot=parallel_snapshot,
                      timeout_criterion_snapshot=criterion_snapshot,
                      scenario_sequence_snapshot=sequence_snapshot,
                      controlled_route_root_snapshot=route_root_snapshot,
                      controlled_background_road_snapshot=background_snapshot,
                      triggerer_lifecycle_snapshot=lifecycle_snapshot, scenario_start_evidence=start_evidence,
                      restored_game_time_at_boundary=target_game_time,
                      source=original, reconstructed=reconstructed, summary=summary)
        print(json.dumps(summary, indent=2))
    except Exception as exc:
        report['failure'] = {'type': type(exc).__name__, 'message': str(exc)}
        raise
    finally:
        try:
            prefix.close(tm, actors, args.tm_port)
            client.get_world().apply_settings(original_settings)
        finally:
            with (args.output_dir / 'report.json').open('x', encoding='utf-8') as stream:
                json.dump(report, stream, indent=2, allow_nan=False)
                stream.write('\n')


if __name__ == '__main__':
    main()
