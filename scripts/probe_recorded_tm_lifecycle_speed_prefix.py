#!/usr/bin/env python3
"""Controlled lifecycle and road-speed recording/replay in fresh episodes."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla
import checkpoint_fixed_props as fixed_props
import checkpoint_scenario_bundle as common
import checkpoint_tm_lifecycle_experiment as lifecycle
import checkpoint_tm_mutation_recorder as mutation
import checkpoint_tm_prefix_reconstruction as prefix
from probe_checkpoint_tm_lifecycle import build_journal
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from srunner.scenarios.background_activity import BackgroundBehavior
from feedback_pipeline.background_road_membership_probe import capture_road_membership, restore_road_membership
from feedback_pipeline.background_road_speed_probe import capture_road_speed_inputs, build_road_speed_probe
from feedback_pipeline.controlled_tm_lifecycle_speed_journal import project_lifecycle_speed
from feedback_pipeline.controlled_tm_settings_journal import SETTINGS, project_lifecycle_settings_speed
from feedback_pipeline.provider_cache_probe import capture_provider_cache, restore_provider_cache
from feedback_pipeline.reactive_road_compare import summarize
from scripts.probe_reactive_tm_road_reconstruction import (TrafficManagerSink, configure_road, continuation,
                                                            provider_by_label, reset_provider)


class RecordedTrafficManager:
    def __init__(self, recorder, tm, actors):
        self.recorder, self.tm, self.actors = recorder, tm, actors

    def set_desired_speed(self, actor, speed):
        labels = [label for label, item in self.actors.items() if label != 'expert' and item.id == actor.id]
        if len(labels) != 1:
            raise RuntimeError('traffic actor is absent or ambiguous')
        return self.recorder.invoke('set_desired_speed', labels[0], {'actor_id': actor.id, 'speed': speed},
                                    lambda: self.tm.set_desired_speed(actor, speed))


def sync_provider_actors(before, actors):
    """Explicit controlled bookkeeping, not a general ScenarioRunner hook."""
    removed = [actor for label, actor in before.items() if label not in actors]
    with CarlaDataProvider._lock:
        for actor in removed:
            CarlaDataProvider._actor_velocity_map.pop(actor, None)
            CarlaDataProvider._actor_location_map.pop(actor, None)
            CarlaDataProvider._actor_transform_map.pop(actor, None)
    for label, actor in actors.items():
        if label not in before:
            CarlaDataProvider.register_actor(actor)


def sample(world, actors, catalog):
    frame = world.get_snapshot().frame
    result = {'boundary': prefix.boundary(world, actors, lifecycle.active_traffic(actors, catalog)),
              'provider': provider_by_label(actors),
              'vehicle_lights': {label: int(actor.get_light_state()) for label, actor in sorted(actors.items())}}
    if world.get_snapshot().frame != frame:
        raise RuntimeError('world advanced during prefix sampling')
    return result


def invoke_setting(recorder, tm, label, actor, operation, value):
    arguments = {'actor_id': actor.id, SETTINGS[operation]: value}
    return recorder.invoke(operation, label, arguments, lambda: getattr(tm, operation)(actor, value))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--tm-port', type=int, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    parser.add_argument('--include-settings', action='store_true',
                        help='record a controlled lights, lane-offset and ignore-settings sequence')
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=False)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    original_settings = client.get_world().get_settings()
    actors, tm, catalog = {}, None, None
    report = {'scope': 'controlled lifecycle plus speed prefix, not a benchmark checkpoint', 'failure': None,
              'limitations': ['only explicitly routed lifecycle, speed and control operations are recorded',
                  'provider membership is updated manually by this controlled harness',
                  'ScenarioRunner concurrency and external mutations are not intercepted',
                  'no full behavior tree, sensors, collision validation or policy rollout']}
    try:
        world, guard, specs, actors, tm = prefix.setup(client, 'Town02', args.tm_port, 0)
        source_episode, weather = world.id, common.get_weather(world)
        source_props, identity = fixed_props.canonical(guard['records']), common.fingerprint('Town02')
        planned = build_journal(world, specs, close_following=True)
        catalog, _ = lifecycle.validate_journal(planned)
        source_initial_ids = {name: actors[name].id for name in planned['initial']}
        source_attributes = {name: dict(actor.attributes) for name, actor in actors.items()}
        reset_provider(world, actors)
        recorder = mutation.MutationRecorder(world)
        projector = project_lifecycle_settings_speed if args.include_settings else project_lifecycle_speed
        source_frames, behavior = [], None
        for index, frame in enumerate(planned['frames']):
            recorder.begin_tick(frame['control'])
            before = dict(actors)
            lifecycle.apply_events(world, actors, tm, args.tm_port, catalog, planned['tm_config'],
                                   frame['events'], recorder.invoke)
            sync_provider_actors(before, actors)
            for label, actor in actors.items():
                if label not in source_attributes:
                    source_attributes[label] = dict(actor.attributes)
            if args.include_settings:
                # Controlled values mirror operation types seen in Town02; this
                # is not interception of the benchmark's actual callers.
                setup_labels = (['traffic'] if index == 0 else ['traffic_new'] if index == 5 else [])
                for label in setup_labels:
                    invoke_setting(recorder, tm, label, actors[label], 'update_vehicle_lights', True)
                    invoke_setting(recorder, tm, label, actors[label], 'vehicle_lane_offset', .1)
                if index == 9:
                    for label in lifecycle.active_traffic(actors, catalog):
                        invoke_setting(recorder, tm, label, actors[label], 'ignore_lights_percentage', 100.)
                        invoke_setting(recorder, tm, label, actors[label], 'ignore_signs_percentage', 100.)
            if index:
                if behavior is None:
                    behavior = configure_road(world, actors['expert'], actors['traffic'], tm)
                    behavior._tm = RecordedTrafficManager(recorder, tm, actors)
                active = [actors[label] for label in lifecycle.active_traffic(actors, catalog)]
                behavior._road_dict['probe-lane'].actors = active
                for actor in list(behavior._actors_speed_perc):
                    if actor not in active:
                        del behavior._actors_speed_perc[actor]
                for actor in active:
                    behavior._actors_speed_perc.setdefault(actor, 50.)
                    location = CarlaDataProvider.get_location(actor)
                    if location is not None:
                        waypoint = world.get_map().get_waypoint(location)
                        if waypoint is None or waypoint.lane_width < behavior._lane_width_threshold:
                            raise RuntimeError('probe requires the ordinary-width road branch')
                behavior._update_road_actors()
                behavior._set_actors_speed()
            recorder.apply_control_and_tick(client, actors['expert'])
            CarlaDataProvider.on_carla_tick()
            source_frames.append(sample(world, actors, catalog))
        trace = recorder.export()
        journal = projector(trace, planned['actors'], planned['initial'], source_initial_ids,
                            planned['tm_config'], args.tm_port, mutation.derive_controlled_journal)
        if [frame['events'] for frame in journal['frames']] != [frame['events'] for frame in planned['frames']]:
            raise RuntimeError('captured lifecycle differs from controlled plan')
        common.atomic_create(args.output_dir / 'source_observations.json', trace)
        common.atomic_create(args.output_dir / 'projected_journal.json', journal)
        source_ids = {name: actor.id for name, actor in actors.items()}
        cache = json.loads(json.dumps(capture_provider_cache(CarlaDataProvider, list(source_ids.values())), allow_nan=False))
        road = json.loads(json.dumps(capture_road_membership(behavior), allow_nan=False))
        survivor = actors['traffic_new']
        inputs = json.loads(json.dumps(capture_road_speed_inputs(behavior, survivor,
                    CarlaDataProvider.get_location(survivor), 1., CarlaDataProvider.get_velocity(actors['expert'])),
                    allow_nan=False))
        behavior._tm = TrafficManagerSink(tm, survivor)
        source_suffix = continuation(client, world, {'expert': actors['expert'], 'traffic': survivor},
                                     behavior, 80, {'throttle': .4})
        fixed_props.validate_current(world, guard)
        prefix.close(tm, actors, args.tm_port, lifecycle.active_traffic(actors, catalog))
        actors, tm = {}, None

        initial_specs = [spec for spec in planned['actors'] if spec['id'] in planned['initial']]
        initial_config = {label: planned['tm_config'][label] for label in planned['initial'] if label != 'expert'}
        world, guard, _, actors, tm = prefix.setup(client, 'Town02', args.tm_port, 0, initial_specs, weather, initial_config)
        if (world.id == source_episode or fixed_props.canonical(guard['records']) != source_props or
                common.fingerprint('Town02') != identity):
            raise RuntimeError('fresh episode, selected assets or fixed props differ')
        replay_initial_ids = {name: actors[name].id for name in planned['initial']}
        replay_attributes = {name: dict(actor.attributes) for name, actor in actors.items()}
        reset_provider(world, actors)
        replay_recorder = mutation.MutationRecorder(world)
        replay_frames = []
        for frame in journal['frames']:
            replay_recorder.begin_tick(frame['control'])
            before = dict(actors)
            lifecycle.apply_events(world, actors, tm, args.tm_port, catalog, planned['tm_config'],
                                   frame['events'], replay_recorder.invoke)
            sync_provider_actors(before, actors)
            for label, actor in actors.items():
                if label not in replay_attributes:
                    replay_attributes[label] = dict(actor.attributes)
            for setting in frame.get('tm_settings', []):
                invoke_setting(replay_recorder, tm, setting['label'], actors[setting['label']],
                               setting['operation'], setting['value'])
            for update in frame['speed_updates']:
                actor, value = actors[update['label']], update['speed']
                replay_recorder.invoke('set_desired_speed', update['label'], {'actor_id': actor.id, 'speed': value},
                                       lambda: tm.set_desired_speed(actor, value))
            replay_recorder.apply_control_and_tick(client, actors['expert'])
            CarlaDataProvider.on_carla_tick()
            replay_frames.append(sample(world, actors, catalog))
        replay_trace = replay_recorder.export()
        common.atomic_create(args.output_dir / 'replay_observations.json', replay_trace)
        replay_projection = projector(replay_trace, planned['actors'], planned['initial'], replay_initial_ids,
                                      planned['tm_config'], args.tm_port, mutation.derive_controlled_journal)
        if replay_projection != journal or source_attributes != replay_attributes:
            raise RuntimeError('replayed operations or actor attributes differ')
        first_difference = next((i + 1 for i, (a, b) in enumerate(zip(source_frames, replay_frames)) if a != b), None)
        report['prefix_first_difference'] = first_difference
        if first_difference is not None:
            report['first_prefix_source'] = source_frames[first_difference - 1]
            report['first_prefix_reconstructed'] = replay_frames[first_difference - 1]
            raise RuntimeError('recorded prefix observations differ')
        target_ids = {name: actor.id for name, actor in actors.items()}
        mapping = {source_ids[name]: actors[name] for name in source_ids}
        restore_provider_cache(CarlaDataProvider, cache, mapping, carla)
        restored, _, _, _ = build_road_speed_probe(inputs, BackgroundBehavior, carla, actors['expert'])
        restore_road_membership(restored, road, mapping)
        restored._map, restored._lane_width_threshold, restored.debug = world.get_map(), 2.25, False
        restored._tm = TrafficManagerSink(tm, actors['traffic_new'])
        replay_suffix = continuation(client, world, {'expert': actors['expert'], 'traffic': actors['traffic_new']},
                                     restored, 80, {'throttle': .4})
        operations = trace['operations']
        report.update(source_initial_actor_ids=source_initial_ids, replay_initial_actor_ids=replay_initial_ids,
                      source_boundary_actor_ids=source_ids, replay_boundary_actor_ids=target_ids,
                      prefix_ticks=len(journal['frames']),
                      lifecycle_operations=sum(r['operation'] != 'set_desired_speed' and r['operation'] not in SETTINGS for r in operations),
                      tm_setting_operations=sum(r['operation'] in SETTINGS for r in operations),
                      speed_operations=sum(r['operation'] == 'set_desired_speed' for r in operations),
                      lifecycle_events=[{'tick': i + 1, **event} for i, frame in enumerate(journal['frames'])
                                        for event in frame['events']],
                      source_prefix=source_frames, replay_prefix=replay_frames,
                      source_suffix=source_suffix, replay_suffix=replay_suffix,
                      suffix_summary=summarize(source_suffix, replay_suffix))
        print(json.dumps({key: report[key] for key in ('prefix_ticks', 'lifecycle_operations', 'tm_setting_operations', 'speed_operations',
                                                        'prefix_first_difference', 'suffix_summary')}, indent=2))
    except Exception as exc:
        report['failure'] = {'type': type(exc).__name__, 'message': str(exc)}
        raise
    finally:
        try:
            prefix.close(tm, actors, args.tm_port, lifecycle.active_traffic(actors, catalog) if actors and catalog else None)
            client.get_world().apply_settings(original_settings)
        finally:
            common.atomic_create(args.output_dir / 'report.json', report)


if __name__ == '__main__':
    main()
