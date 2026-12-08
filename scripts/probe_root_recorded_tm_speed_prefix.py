#!/usr/bin/env python3
"""Record background speed calls while a controlled route root is running."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla
import py_trees
import checkpoint_fixed_props as fixed_props
import checkpoint_scenario_bundle as common
import checkpoint_tm_mutation_recorder as mutation
import checkpoint_tm_prefix_reconstruction as prefix
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from srunner.scenariomanager.scenarioatomics.atomic_behaviors import ScenarioTriggerer, ScenarioTimeout
from srunner.scenariomanager.scenarioatomics.atomic_criteria import ScenarioTimeoutTest
from srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions import DriveDistance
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
from feedback_pipeline.controlled_tm_speed_journal import project_speed_journal
from feedback_pipeline.drive_distance_checkpoint import capture_drive_distance, restore_drive_distance
from feedback_pipeline.provider_cache_probe import capture_provider_cache, restore_provider_cache
from feedback_pipeline.running_scenario_triggerer import (capture_running_triggerer, restore_running_triggerer,
                                                            validate_triggerer_environment)
from feedback_pipeline.scenario_timeout_checkpoint import capture_scenario_timeout, restore_scenario_timeout
from feedback_pipeline.scenario_timeout_criterion import capture_timeout_criterion, restore_timeout_criterion
from feedback_pipeline.scenario_triggerer_compare import (summarize_continuations, summarize_drive_distance,
    summarize_scenario_timeout, summarize_timeout_criterion, summarize_scenario_sequence, summarize_linked_start,
    summarize_route_root, summarize_background_road)
from scripts.probe_reactive_tm_road_reconstruction import (TrafficManagerSink, configure_road, reset_provider)
from scripts.probe_recorded_tm_speed_prefix import RecordedTrafficManager, sample
from scripts.probe_reconstructed_scenario_triggerer import continuation, make_route


class RecordedRoadSink(RecordedTrafficManager):
    """Record the one explicitly owned road-speed call and expose it to the adapter."""
    def __init__(self, recorder, tm, traffic):
        super().__init__(recorder, tm, traffic)
        self.calls = []

    def set_desired_speed(self, actor, speed):
        result = super().set_desired_speed(actor, speed)
        self.calls.append(speed)
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--tm-port', type=int, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    parser.add_argument('--suffix-frames', type=int, default=80)
    args = parser.parse_args()
    if not 1 <= args.suffix_frames <= 100:
        raise ValueError('suffix frames must be between 1 and 100')
    args.output_dir.mkdir(parents=True, exist_ok=False)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    original_settings = client.get_world().get_settings()
    actors, tm = {}, None
    report = {'scope': 'controlled root and recorded TM-speed prefix; not a benchmark checkpoint', 'failure': None,
        'limitations': ['only explicitly routed desired-speed and expert-control operations are recorded',
            'root and background road subset are manually assembled; no dynamic scenario worker',
            'first prefix tick has no road speed command; background is attached after provider refresh',
            'route and trigger registry are reused; the target tree is restored rather than replayed during prefix',
            'no full background update, other TM operations, sensors, VAD/PDM or collision validation',
            'matching sampled observations do not prove hidden simulator or TM state equality']}
    try:
        world, guard, specs, actors, tm = prefix.setup(client, 'Town02', args.tm_port, 17)
        source_episode, weather = world.id, common.get_weather(world)
        source_props, identity = fixed_props.canonical(guard['records']), common.fingerprint('Town02')
        attributes = {name: dict(actor.attributes) for name, actor in actors.items()}
        source_ids = {name: actor.id for name, actor in actors.items()}
        reset_provider(world, actors)
        CarlaDataProvider._map = world.get_map()
        board = py_trees.blackboard.Blackboard()
        board.__dict__.pop('ScenarioTimeout_feedback_controlled_timeout', None)
        GameTime.restart()
        recorder = mutation.MutationRecorder(world)
        history = [{'brake': 1.0} for _ in range(40)] + [{'throttle': .4} for _ in range(20)]
        frames, root, start_evidence = [], None, None
        criterion_route = 'feedback_controlled_scenario_active'
        for index, control in enumerate(history):
            recorder.begin_tick(control)
            if root is not None:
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
                background_node = ControlledBackgroundRoad()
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
                road._tm = RecordedRoadSink(recorder, tm, actors['traffic'])
                background_node.attach(road, actors['traffic'])
            frames.append(sample(world, actors))
        trace = recorder.export()
        journal = project_speed_journal(trace, source_ids['expert'])
        common.atomic_create(args.output_dir / 'source_observations.json', trace)
        common.atomic_create(args.output_dir / 'projected_journal.json', journal)
        if len(journal['frames']) != 60 or len(trace['operations']) != 59:
            raise RuntimeError('expected 60 controlled ticks and 59 background speed calls')
        lifecycle_snapshot = capture_running_triggerer(triggerer, board)
        distance_snapshot = capture_drive_distance(distance)
        timeout_snapshot = capture_scenario_timeout(timeout, board)
        parallel_snapshot = capture_running_parallel(parallel)
        sequence_snapshot = capture_scenario_sequence(sequence, board, criterion_route)
        criterion_snapshot = capture_timeout_criterion(criterion_tree, board, criterion_route)
        root_snapshot = capture_controlled_route_root(root, board, criterion_route)
        cache = json.loads(json.dumps(capture_provider_cache(CarlaDataProvider, list(source_ids.values())), allow_nan=False))
        location = CarlaDataProvider.get_location(actors['traffic'])
        background_snapshot = json.loads(json.dumps({'lifecycle': capture_background_lifecycle(background_node),
            'membership': capture_road_membership(road),
            'inputs': capture_road_speed_inputs(road, actors['traffic'], location, 1.0,
                                                CarlaDataProvider.get_velocity(actors['expert']))}, allow_nan=False))
        if distance_snapshot['accumulated_distance'] <= 1e-6:
            raise RuntimeError('controlled prefix did not move the distance-condition actor')
        road._tm = TrafficManagerSink(tm, actors['traffic'])
        original = continuation(client, world, actors, triggerer, board, args.suffix_frames,
            distance, parallel, timeout, criterion_tree, criterion, criterion_route, sequence,
            True, root, background_node, root_before_step=True)
        fixed_props.validate_current(world, guard)
        prefix.close(tm, actors, args.tm_port)
        actors, tm = {}, None

        world, guard, _, actors, tm = prefix.setup(client, 'Town02', args.tm_port, 17, specs, weather)
        if (world.id == source_episode or fixed_props.canonical(guard['records']) != source_props or
                {name: dict(actor.attributes) for name, actor in actors.items()} != attributes or
                common.fingerprint('Town02') != identity):
            raise RuntimeError('fresh episode, selected assets, fixed props or actor attributes differ')
        target_ids = {name: actor.id for name, actor in actors.items()}
        reset_provider(world, actors)
        CarlaDataProvider._map = world.get_map()
        replay_recorder = mutation.MutationRecorder(world)
        replay_frames = []
        for item in journal['frames']:
            replay_recorder.begin_tick(item['expert_control'])
            if item['traffic_desired_speed'] is not None:
                value = item['traffic_desired_speed']
                replay_recorder.invoke('set_desired_speed', 'traffic', {'speed': value},
                                       lambda: tm.set_desired_speed(actors['traffic'], value))
            replay_recorder.apply_control_and_tick(client, actors['expert'])
            CarlaDataProvider.on_carla_tick()
            replay_frames.append(sample(world, actors))
        replay_trace = replay_recorder.export()
        common.atomic_create(args.output_dir / 'replay_observations.json', replay_trace)
        if project_speed_journal(replay_trace, target_ids['expert']) != journal:
            raise RuntimeError('replayed operations do not match projected journal')
        mismatch = next((i + 1 for i, (a, b) in enumerate(zip(frames, replay_frames)) if a != b), None)
        report['prefix_first_difference'] = mismatch
        if mismatch is not None:
            report.update(first_prefix_source=frames[mismatch - 1], first_prefix_reconstructed=replay_frames[mismatch - 1])
            raise RuntimeError('recorded prefix observations differ')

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
        target_road._tm = TrafficManagerSink(tm, actors['traffic'])
        target_background = ControlledBackgroundRoad()
        target_background.attach(target_road, actors['traffic'])
        restore_background_lifecycle(target_background, background_snapshot['lifecycle'])
        target_criterion = ScenarioTimeoutTest(actors['expert'], criterion_snapshot['scenario_name'])
        target_root = build_controlled_route_root(target_triggerer, target_sequence, target_criterion,
                                                   criterion_route, target_background)
        target_criterion_tree = target_root.children[1].children[1]
        restore_timeout_criterion(target_criterion_tree, board, criterion_snapshot)
        restore_scenario_sequence(target_sequence, board, sequence_snapshot)
        restore_controlled_route_root(target_root, board, root_snapshot)
        if capture_running_triggerer(target_triggerer, board) != lifecycle_snapshot:
            raise RuntimeError('triggerer differs after restoring target root')
        reconstructed = continuation(client, world, actors, target_triggerer, board, args.suffix_frames,
            target_distance, target_parallel, target_timeout, target_criterion_tree, target_criterion,
            criterion_route, target_sequence, True, target_root, target_background, root_before_step=True)
        summary = summarize_continuations(original, reconstructed, names)
        del summary['completed_first_scenario_remained_inactive']
        summary.update(summarize_linked_start(original, reconstructed, criterion_route))
        summary.update(summarize_drive_distance(original, reconstructed))
        summary.update(summarize_scenario_timeout(original, reconstructed))
        summary.update(summarize_timeout_criterion(original, reconstructed))
        summary.update(summarize_scenario_sequence(original, reconstructed))
        summary.update(summarize_route_root(original, reconstructed))
        summary.update(summarize_background_road(original, reconstructed))
        report.update(source_actor_ids=source_ids, reconstructed_actor_ids=target_ids,
            scenario_start_evidence=start_evidence, triggerer_lifecycle_snapshot=lifecycle_snapshot,
            drive_distance_snapshot=distance_snapshot, scenario_timeout_snapshot=timeout_snapshot,
            controlled_parallel_snapshot=parallel_snapshot, scenario_sequence_snapshot=sequence_snapshot,
            timeout_criterion_snapshot=criterion_snapshot, controlled_route_root_snapshot=root_snapshot,
            controlled_background_road_snapshot=background_snapshot, restored_game_time_at_boundary=target_clock,
            prefix_ticks=len(journal['frames']), speed_operations=len(trace['operations']),
            source_prefix=frames, reconstructed_prefix=replay_frames,
            source=original, reconstructed=reconstructed, summary=summary)
        print(json.dumps({key: report[key] for key in ('prefix_ticks', 'speed_operations', 'prefix_first_difference', 'summary')}, indent=2))
    except Exception as exc:
        report['failure'] = {'type': type(exc).__name__, 'message': str(exc)}
        raise
    finally:
        try:
            prefix.close(tm, actors, args.tm_port)
            client.get_world().apply_settings(original_settings)
        finally:
            common.atomic_create(args.output_dir / 'report.json', report)


if __name__ == '__main__':
    main()
