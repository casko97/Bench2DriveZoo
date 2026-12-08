#!/usr/bin/env python3
"""Compare a restricted road update after reactive TM prefix reconstruction."""
import argparse
import json
import math
from pathlib import Path
from types import SimpleNamespace
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla
import checkpoint_fixed_props as fixed_props
import checkpoint_live_vehicles as live
import checkpoint_scenario_bundle as common
import checkpoint_tm_prefix_reconstruction as prefix
from checkpoint_tm_reactive_probe import record_step
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from srunner.scenarios.background_activity import BackgroundBehavior
from feedback_pipeline.background_road_membership_probe import capture_road_membership, restore_road_membership
from feedback_pipeline.background_road_speed_probe import capture_road_speed_inputs, build_road_speed_probe
from feedback_pipeline.provider_cache_probe import capture_provider_cache, restore_provider_cache
from feedback_pipeline.reactive_road_compare import summarize


class TrafficManagerSink:
    """Record and forward the one TM method used by the road-speed step."""
    def __init__(self, tm, traffic):
        self.tm, self.traffic, self.calls = tm, traffic, []

    def set_desired_speed(self, actor, speed):
        if actor.id != self.traffic.id:
            raise RuntimeError('unexpected traffic actor')
        self.calls.append(speed)
        return self.tm.set_desired_speed(actor, speed)


class MultiTrafficManagerSink:
    """Record desired-speed calls for two explicitly identified road actors."""
    def __init__(self, tm, traffic, auxiliary):
        self.tm, self.actor_ids, self.calls = tm, {traffic.id, auxiliary.id}, []
        if len(self.actor_ids) != 2:
            raise ValueError('road actors must be distinct')

    def set_desired_speed(self, actor, speed):
        if actor.id not in self.actor_ids:
            raise RuntimeError('unexpected traffic actor')
        self.calls.append((actor.id, speed))
        return self.tm.set_desired_speed(actor, speed)


def reset_provider(world, actors):
    # This is a private process with no other provider users. No pool entries
    # are installed; actor creation and lifetime belong to the CARLA backend.
    with CarlaDataProvider._lock:
        CarlaDataProvider._actor_velocity_map.clear()
        CarlaDataProvider._actor_location_map.clear()
        CarlaDataProvider._actor_transform_map.clear()
        CarlaDataProvider._all_actors = None
        CarlaDataProvider._world = world
    CarlaDataProvider.register_actors(list(actors.values()))


def provider_by_label(actors):
    result = {}
    for label, actor in sorted(actors.items()):
        row = dict(capture_provider_cache(CarlaDataProvider, [actor.id])['actors'][0])
        del row['source_actor_id']
        result[label] = row
    return result


def configure_road(world, ego, traffic, tm):
    location = CarlaDataProvider.get_location(ego)
    waypoint = world.get_map().get_waypoint(location)
    if waypoint is None:
        raise RuntimeError('ego waypoint unavailable')
    behavior = object.__new__(BackgroundBehavior)
    behavior._route, behavior._route_index = [waypoint], 0
    behavior._ego_wp, behavior._ego_actor = waypoint, ego
    behavior._min_radius, behavior._max_radius = 0., 100.
    behavior._scenario_junction_entry, behavior._scenario_junction_entry_distance = False, 15.
    behavior._map, behavior._lane_width_threshold, behavior.debug = world.get_map(), 2.25, False
    behavior._road_dict = {'probe-lane': SimpleNamespace(actors=[traffic])}
    behavior._scenario_stopped_actors, behavior._scenario_stopped_back_actors = [], []
    behavior._actors_speed_perc = {traffic: 50.}
    behavior._ego_target_speed, behavior._scenario_max_speed = ego.get_speed_limit(), 0
    behavior._tm = TrafficManagerSink(tm, traffic)
    return behavior


def continuation(client, world, actors, behavior, count, expert_control, extra_actor=None, extra_road_actor=False,
                 after_tick=None, control_for_tick=None, observe_control=None, recorder=None,
                 normalize_recorded_control=None, journal_replay=None, road_adapter=None):
    output = []
    for index in range(count):
        if recorder is not None:
            action = expert_control if control_for_tick is None else control_for_tick(index)
            recorder.begin_tick(normalize_recorded_control(action) if normalize_recorded_control else action)
        location = CarlaDataProvider.get_location(actors['traffic'])
        waypoint = world.get_map().get_waypoint(location)
        if waypoint is None or waypoint.lane_width < behavior._lane_width_threshold:
            raise RuntimeError('probe requires the ordinary-width road branch')
        if journal_replay is not None:
            if recorder is not None or behavior._tm is not journal_replay:
                raise ValueError('continuation replay requires its own traffic-manager sink')
            journal_replay.begin_tick(index)
        behavior._tm.calls.clear()
        if road_adapter is None:
            behavior._update_road_actors()
            behavior._set_actors_speed()
        else:
            if extra_road_actor or journal_replay is not None or recorder is not None or road_adapter.background is not behavior:
                raise ValueError('controlled road adapter requires its own single-actor continuation')
            road_adapter.tick_once()
        if journal_replay is not None:
            journal_replay.finish_tick()
        if extra_road_actor:
            if extra_actor is None:
                raise RuntimeError('missing auxiliary road actor')
            calls = behavior._tm.calls
            if len(calls) != 2 or {item[0] for item in calls} != {actors['traffic'].id, extra_actor.id}:
                raise RuntimeError('unexpected desired-speed commands')
            speeds = dict(calls)
            desired_speed = speeds[actors['traffic'].id]
        else:
            if len(behavior._tm.calls) != 1:
                raise RuntimeError('unexpected desired-speed commands')
            desired_speed = behavior._tm.calls[0][1] if road_adapter is not None else behavior._tm.calls[0]
        percentage = behavior._actors_speed_perc[actors['traffic']]
        if recorder is None:
            action = expert_control if control_for_tick is None else control_for_tick(index)
        frame_before = world.get_snapshot().frame
        if recorder is None:
            sampled = record_step(client, world, actors, action)
        else:
            import vehicle_physics_checkpoint as vehicle
            recorder.apply_control_and_tick(client, actors['expert'])
            states = {label: vehicle.sample(world, actor) for label, actor in actors.items()}
            distance = math.dist(states['expert']['location'], states['traffic']['location'])
            if distance < 6.0:
                raise RuntimeError('stopped before a close vehicle approach (center distance below 6 m)')
            control = actors['traffic'].get_control()
            sampled = {'states': states, 'traffic_control': {key: getattr(control, key) for key in common.CONTROL_FIELDS},
                       'center_distance_m': distance}
        if observe_control is not None:
            frame_after = world.get_snapshot().frame
            observed = actors['expert'].get_control()
            if world.get_snapshot().frame != frame_after:
                raise RuntimeError('world advanced during control observation')
            observe_control(frame_before, frame_after, action,
                            {name: getattr(observed, name) for name in common.CONTROL_FIELDS})
        CarlaDataProvider.on_carla_tick()
        row = {'states': sampled['states'], 'traffic_control': sampled['traffic_control'],
                       'center_distance_m': sampled['center_distance_m'],
                       'provider': provider_by_label(actors), 'road_percentage': percentage,
                       'desired_speed': desired_speed}
        if road_adapter is not None:
            row['lifecycle_road'] = road_adapter.last
        if extra_actor is not None:
            from scripts.probe_provider_batch_reconstruction import sample as sample_batch_actor
            row['batch_aux'] = {'state': sample_batch_actor(extra_actor),
                                'provider': provider_by_label({'aux': extra_actor})['aux']}
            if extra_road_actor:
                row['batch_aux'].update(road_percentage=behavior._actors_speed_perc[extra_actor],
                                        desired_speed=speeds[extra_actor.id],
                                        ego_center_distance_m=extra_actor.get_location().distance(actors['expert'].get_location()))
        output.append(row)
        if after_tick is not None:
            after_tick(world.get_snapshot())
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--tm-port', type=int, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    parser.add_argument('--suffix-frames', type=int, default=20)
    parser.add_argument('--expert-throttle', type=float, default=0.0,
                        help='positive throttle moves the expert; zero applies full brake')
    args = parser.parse_args()
    if not 1 <= args.suffix_frames <= 100:
        raise ValueError('suffix frames must be between 1 and 100')
    if not math.isfinite(args.expert_throttle) or not 0 <= args.expert_throttle <= 1:
        raise ValueError('expert throttle must be between 0 and 1')
    expert_control = {'throttle': args.expert_throttle} if args.expert_throttle else {'brake': 1.0}
    args.output_dir.mkdir(parents=True, exist_ok=False)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    original_settings = client.get_world().get_settings()
    actors, tm = {}, None
    report = {'scope': 'controlled reactive TM prefix and restricted road update; not full scenario checkpoint',
              'expert_control': expert_control,
              'failure': None, 'limitations': ['declared prefix reconstruction, not portable TM state',
                  'road state and route waypoint are synthetic and fixed during continuation',
                  'no full ScenarioRunner tree, sensors, actor lifecycle or collision validation',
                  'sole tick owner and no external mutation are required']}
    try:
        world, guard, specs, actors, tm = prefix.setup(client, 'Town02', args.tm_port, 17)
        initial_weather = common.get_weather(world)
        history = [{'brake': 1.0} for _ in range(60)]
        for action in history:
            record_step(client, world, actors, action)
        reset_provider(world, actors)
        CarlaDataProvider.on_carla_tick()
        source_ids = {name: actor.id for name, actor in actors.items()}
        behavior = configure_road(world, actors['expert'], actors['traffic'], tm)
        cache = json.loads(json.dumps(capture_provider_cache(CarlaDataProvider, list(source_ids.values())), allow_nan=False))
        road = json.loads(json.dumps(capture_road_membership(behavior), allow_nan=False))
        location = CarlaDataProvider.get_location(actors['traffic'])
        inputs = json.loads(json.dumps(capture_road_speed_inputs(behavior, actors['traffic'], location, 1.,
                                    CarlaDataProvider.get_velocity(actors['expert'])), allow_nan=False))
        frame = world.get_snapshot().frame
        recipe_path = args.output_dir / 'tm_recipe.json'
        live.capture_reactive_traffic(client, world, tm, actors, guard, specs, 17, history, initial_weather, recipe_path)
        if world.get_snapshot().frame != frame:
            raise RuntimeError('world advanced during capture')
        original = continuation(client, world, actors, behavior, args.suffix_frames, expert_control)
        fixed_props.validate_current(world, guard)
        prefix.close(tm, actors, args.tm_port)
        actors, tm = {}, None
        world, actors, tm, _, _ = live.restore_reactive_traffic(client, recipe_path, args.tm_port)
        target_ids = {name: actor.id for name, actor in actors.items()}
        mapping = {source_ids[name]: actors[name] for name in source_ids}
        reset_provider(world, actors)
        restore_provider_cache(CarlaDataProvider, cache, mapping, carla)
        restored, _, _, _ = build_road_speed_probe(inputs, BackgroundBehavior, carla, actors['expert'])
        restore_road_membership(restored, road, mapping)
        restored._map, restored._lane_width_threshold, restored.debug = world.get_map(), 2.25, False
        restored._tm = TrafficManagerSink(tm, actors['traffic'])
        observed_cache = provider_by_label(actors)
        expected_cache = {name: {k: v for k, v in row.items() if k != 'source_actor_id'}
                          for name, row in zip(source_ids, cache['actors'])}
        if observed_cache != expected_cache:
            raise RuntimeError('provider cache differs after actor remapping')
        reconstructed = continuation(client, world, actors, restored, args.suffix_frames, expert_control)
        report.update(source_actor_ids=source_ids, reconstructed_actor_ids=target_ids,
                      captured_road_membership=road, captured_provider_cache=cache,
                      source=original, reconstructed=reconstructed,
                      tm_boundary_verified_by_backend=True, summary=summarize(original, reconstructed))
        print(json.dumps(report['summary'], indent=2))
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
