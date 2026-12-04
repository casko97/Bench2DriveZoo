#!/usr/bin/env python3
"""Record and reconstruct a controlled prefix with per-tick TM speed calls."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla
import checkpoint_fixed_props as fixed_props
import checkpoint_scenario_bundle as common
import checkpoint_tm_mutation_recorder as mutation
import checkpoint_tm_prefix_reconstruction as prefix
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from srunner.scenarios.background_activity import BackgroundBehavior
from feedback_pipeline.background_road_membership_probe import capture_road_membership, restore_road_membership
from feedback_pipeline.background_road_speed_probe import capture_road_speed_inputs, build_road_speed_probe
from feedback_pipeline.controlled_tm_speed_journal import project_speed_journal
from feedback_pipeline.provider_cache_probe import capture_provider_cache, restore_provider_cache
from feedback_pipeline.reactive_road_compare import summarize
from scripts.probe_reactive_tm_road_reconstruction import (TrafficManagerSink, configure_road, continuation,
                                                            provider_by_label, reset_provider)


class RecordedTrafficManager:
    def __init__(self, recorder, tm, traffic):
        self.recorder, self.tm, self.traffic = recorder, tm, traffic

    def set_desired_speed(self, actor, speed):
        if actor.id != self.traffic.id:
            raise RuntimeError('unexpected traffic actor')
        return self.recorder.invoke('set_desired_speed', 'traffic', {'speed': speed},
                                    lambda: self.tm.set_desired_speed(actor, speed))


def sample(world, actors):
    return {'boundary': prefix.boundary(world, actors), 'provider': provider_by_label(actors)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--tm-port', type=int, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=False)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    original_settings = client.get_world().get_settings()
    actors, tm = {}, None
    report = {'scope': 'controlled recorded TM-speed prefix, not a benchmark checkpoint', 'failure': None,
              'limitations': ['only explicitly routed desired-speed and control operations are recorded',
                  'setup, ScenarioRunner concurrency and external mutations are not intercepted',
                  'provider and road subsets do not reconstruct a full behavior tree',
                  'no sensors, dynamic lifecycle, collision validation or policy rollout']}
    try:
        world, guard, specs, actors, tm = prefix.setup(client, 'Town02', args.tm_port, 17)
        source_episode, weather = world.id, common.get_weather(world)
        source_props, identity = fixed_props.canonical(guard['records']), common.fingerprint('Town02')
        attributes = {name: dict(actor.attributes) for name, actor in actors.items()}
        source_ids = {name: actor.id for name, actor in actors.items()}
        reset_provider(world, actors)
        recorder = mutation.MutationRecorder(world)
        source_frames, behavior = [], None
        for index in range(60):
            recorder.begin_tick({'brake': 1.0})
            if index:
                if behavior is None:
                    behavior = configure_road(world, actors['expert'], actors['traffic'], tm)
                    behavior._tm = RecordedTrafficManager(recorder, tm, actors['traffic'])
                location = CarlaDataProvider.get_location(actors['traffic'])
                waypoint = world.get_map().get_waypoint(location)
                if waypoint is None or waypoint.lane_width < behavior._lane_width_threshold:
                    raise RuntimeError('probe requires the ordinary-width road branch')
                behavior._update_road_actors()
                behavior._set_actors_speed()
            recorder.apply_control_and_tick(client, actors['expert'])
            CarlaDataProvider.on_carla_tick()
            source_frames.append(sample(world, actors))
        trace = recorder.export()
        journal = project_speed_journal(trace, source_ids['expert'])
        common.atomic_create(args.output_dir / 'source_observations.json', trace)
        common.atomic_create(args.output_dir / 'projected_journal.json', journal)
        cache = json.loads(json.dumps(capture_provider_cache(CarlaDataProvider, list(source_ids.values())), allow_nan=False))
        road = json.loads(json.dumps(capture_road_membership(behavior), allow_nan=False))
        location = CarlaDataProvider.get_location(actors['traffic'])
        inputs = json.loads(json.dumps(capture_road_speed_inputs(behavior, actors['traffic'], location, 1.,
                                    CarlaDataProvider.get_velocity(actors['expert'])), allow_nan=False))
        behavior._tm = TrafficManagerSink(tm, actors['traffic'])
        source_suffix = continuation(client, world, actors, behavior, 80, {'throttle': .4})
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
        first_prefix_difference = next((i + 1 for i, (a, b) in enumerate(zip(source_frames, replay_frames)) if a != b), None)
        report['prefix_first_difference'] = first_prefix_difference
        if first_prefix_difference is not None:
            report['first_prefix_source'] = source_frames[first_prefix_difference - 1]
            report['first_prefix_reconstructed'] = replay_frames[first_prefix_difference - 1]
            raise RuntimeError('recorded prefix observations differ')
        mapping = {source_ids[name]: actors[name] for name in source_ids}
        restore_provider_cache(CarlaDataProvider, cache, mapping, carla)
        restored, _, _, _ = build_road_speed_probe(inputs, BackgroundBehavior, carla, actors['expert'])
        restore_road_membership(restored, road, mapping)
        restored._map, restored._lane_width_threshold, restored.debug = world.get_map(), 2.25, False
        restored._tm = TrafficManagerSink(tm, actors['traffic'])
        reconstructed_suffix = continuation(client, world, actors, restored, 80, {'throttle': .4})
        report.update(source_actor_ids=source_ids, reconstructed_actor_ids=target_ids,
                      prefix_ticks=len(journal['frames']), speed_operations=len(trace['operations']),
                      source_prefix=source_frames, reconstructed_prefix=replay_frames,
                      source_suffix=source_suffix, reconstructed_suffix=reconstructed_suffix,
                      suffix_summary=summarize(source_suffix, reconstructed_suffix))
        print(json.dumps({key: report[key] for key in ('prefix_ticks', 'speed_operations', 'prefix_first_difference',
                                                        'suffix_summary')}, indent=2))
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
