#!/usr/bin/env python3
"""Compare a road-speed calculation using live CARLA actor and provider data."""
import argparse
import hashlib
import inspect
import json
from pathlib import Path
from types import SimpleNamespace
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from srunner.scenarios.background_activity import BackgroundBehavior
from feedback_pipeline.background_road_speed_probe import capture_road_speed_inputs, build_road_speed_probe
from feedback_pipeline.background_road_membership_probe import capture_road_membership, restore_road_membership
from feedback_pipeline.provider_cache_probe import capture_provider_cache, restore_provider_cache
from feedback_pipeline.benchmark_background_tm_trace import BackgroundTrafficManagerTrace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--tm-port', type=int, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    world = client.get_world()
    original_settings = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode, settings.fixed_delta_seconds = True, .05
    actors, tm = [], None
    records = []

    class Sink:
        def emit(self, kind, **fields):
            records.append(dict(kind=kind, **fields))

    def context():
        snapshot = world.get_snapshot()
        return {'frame': snapshot.frame, 'elapsed_seconds': snapshot.timestamp.elapsed_seconds}

    try:
        world.apply_settings(settings)
        world = client.load_world('Town02', reset_settings=False)
        tm = client.get_trafficmanager(args.tm_port)
        tm.set_synchronous_mode(True)
        tm.set_random_device_seed(0)
        blueprint = world.get_blueprint_library().find('vehicle.audi.tt')
        points = world.get_map().get_spawn_points()
        for spawn in points:
            ego = world.try_spawn_actor(blueprint, spawn)
            if ego is not None:
                actors.append(ego)
                break
        if not actors:
            raise RuntimeError('could not spawn ego probe actor')
        # CARLA actor snapshots are populated on a tick; reading immediately
        # after spawn can return stale/default transforms.
        world.tick()
        ego_waypoint = world.get_map().get_waypoint(ego.get_location())
        for distance in (35., 34., 36., 33., 37.):
            for candidate in ego_waypoint.next(distance):
                transform = candidate.transform
                transform.location.z += .3
                actor = world.try_spawn_actor(blueprint, transform)
                if actor is not None:
                    actors.append(actor)
                    break
            if len(actors) == 2:
                break
        if len(actors) != 2:
            raise RuntimeError('could not spawn source actor ahead on ego lane')
        world.tick()
        for spawn in points:
            if any(spawn.location.distance(actor.get_location()) < 12 for actor in actors):
                continue
            actor = world.try_spawn_actor(blueprint, spawn)
            if actor is not None:
                actors.append(actor)
                break
        if len(actors) != 3:
            raise RuntimeError('could not spawn three separated probe actors')
        ego, original_actor, target_actor = actors
        original_actor.set_autopilot(True, args.tm_port)
        target_actor.set_autopilot(True, args.tm_port)
        # This process has a private provider; its cache is populated by the
        # normal provider tick callback from real actor reads.
        CarlaDataProvider._world = world
        CarlaDataProvider.register_actors(actors)
        world.tick()
        forward = ego.get_transform().get_forward_vector()
        ego.set_target_velocity(carla.Vector3D(forward.x * 5, forward.y * 5, 0))
        world.tick()
        CarlaDataProvider.on_carla_tick()
        frame_before = world.get_snapshot().frame
        actor_location = CarlaDataProvider.get_location(original_actor)
        ego_location = CarlaDataProvider.get_location(ego)
        ego_velocity = CarlaDataProvider.get_velocity(ego)
        waypoint = world.get_map().get_waypoint(ego_location)
        if actor_location is None or waypoint is None:
            raise RuntimeError('provider location or ego waypoint unavailable')
        original = object.__new__(BackgroundBehavior)
        original._route = [waypoint]
        original._route_index = 0
        original._ego_wp = waypoint
        original._ego_actor = ego
        # A wide controlled interval makes the real sampled distance exercise
        # the calculation's interior instead of its min/max clamps.
        original._min_radius, original._max_radius = 0., 100.
        original._scenario_junction_entry = False
        original._scenario_junction_entry_distance = 15.
        original._ego_target_speed = ego.get_speed_limit()
        original._scenario_max_speed = 0
        # One normal actor plus an actor whose speed is scenario-controlled.
        original._actors_speed_perc = {ego: 17.}
        original._road_dict = {'probe-lane': SimpleNamespace(actors=[original_actor, ego])}
        original._scenario_stopped_actors = [ego]
        original._scenario_stopped_back_actors = []
        original._map = world.get_map()
        original._lane_width_threshold = 2.25
        original.debug = False
        source_waypoint = original._map.get_waypoint(actor_location)
        if source_waypoint is None or source_waypoint.lane_width < original._lane_width_threshold:
            raise RuntimeError('probe requires the ordinary-width road branch')
        state = json.loads(json.dumps(capture_road_speed_inputs(
            original, original_actor, actor_location, 1., ego_velocity), allow_nan=False))
        membership = json.loads(json.dumps(capture_road_membership(original), allow_nan=False))
        original._update_road_actors()
        reconstructed, rebuilt_location, multiplier, cached_velocity = build_road_speed_probe(
            state, BackgroundBehavior, carla, ego)
        restore_road_membership(reconstructed, membership, {original_actor.id: target_actor, ego.id: ego})
        reconstructed._map = world.get_map()
        reconstructed._lane_width_threshold = original._lane_width_threshold
        reconstructed.debug = False
        if cached_velocity != CarlaDataProvider.get_velocity(ego):
            raise RuntimeError('provider cache changed across the comparison')
        # The target is elsewhere in the live world. Restore the selected source
        # cache fields onto it to isolate this method's Python bookkeeping.
        source_cache = json.loads(json.dumps(capture_provider_cache(CarlaDataProvider, [original_actor.id]),
                                             allow_nan=False))
        target_cache_before = capture_provider_cache(CarlaDataProvider, [target_actor.id])
        restore_provider_cache(CarlaDataProvider, source_cache, {original_actor.id: target_actor}, carla)
        target_cache_restored = capture_provider_cache(CarlaDataProvider, [target_actor.id])
        if any(source_cache['actors'][0][key] != target_cache_restored['actors'][0][key]
               for key in ('velocity', 'location', 'transform')):
            raise RuntimeError('restored provider cache fields differ from source')
        reconstructed._update_road_actors()
        source_percentage = original._actors_speed_perc[original_actor]
        target_percentage = reconstructed._actors_speed_perc[target_actor]
        if source_percentage != target_percentage:
            raise RuntimeError('road speed percentages differ')
        if original._actors_speed_perc[ego] != 17. or reconstructed._actors_speed_perc[ego] != 17.:
            raise RuntimeError('scenario-controlled actor was not skipped')
        if not 0 < source_percentage < 100:
            raise RuntimeError('source percentage is saturated: percentage={}, distance={}, behind={}'.format(
                source_percentage, actor_location.distance(waypoint.transform.location),
                original._is_location_behind_ego(actor_location)))
        tracer = BackgroundTrafficManagerTrace(Sink(), context)
        original._tm = tracer.proxy(tm)
        reconstructed._tm = tracer.proxy(tm)
        reconstructed._scenario_max_speed = original._scenario_max_speed
        # Avoid applying the synthetic stopped-actor sentinel to the real ego.
        del original._actors_speed_perc[ego]
        del reconstructed._actors_speed_perc[ego]
        original._set_actors_speed()
        reconstructed._set_actors_speed()
        starts = [row for row in records if row['kind'] == 'background_tm_begin']
        ends = [row for row in records if row['kind'] == 'background_tm_end']
        if (len(starts) != 2 or len(ends) != 2 or any(row.get('method_error') for row in ends) or
                any(row['kind'] == 'trace_error' for row in records) or
                [row['method'] for row in starts] != ['set_desired_speed', 'set_desired_speed'] or
                [row['call_id'] for row in starts] != [row['call_id'] for row in ends] or
                [row['args'][0]['actor_id'] for row in starts] != [original_actor.id, target_actor.id] or
                starts[0]['args'][1] != starts[1]['args'][1]):
            raise RuntimeError('TM commands differ or tracing failed')
        frame_after = world.get_snapshot().frame
        if frame_after != frame_before:
            raise RuntimeError('world advanced during the sampled comparison')
        world.tick()
        CarlaDataProvider.on_carla_tick()
        target_cache_after_tick = capture_provider_cache(CarlaDataProvider, [target_actor.id])
        if target_cache_after_tick['actors'][0]['location'] == target_cache_restored['actors'][0]['location']:
            raise RuntimeError('target cache unexpectedly retained source location after provider tick')
        report = {'scope': 'controlled live road-actor update; not simulator replay',
                  'map': world.get_map().name, 'frame_before': frame_before, 'frame_after': frame_after,
                  'actor_ids': {'ego': ego.id, 'original': original_actor.id, 'target': target_actor.id},
                  'ego_waypoint': {'road_id': waypoint.road_id, 'section_id': waypoint.section_id,
                                   'lane_id': waypoint.lane_id, 's': waypoint.s},
                  'captured_inputs': state, 'captured_road_membership': membership,
                  'source_provider_cache': source_cache, 'target_provider_cache_before': target_cache_before,
                  'target_provider_cache_restored': target_cache_restored,
                  'target_provider_cache_after_tick': target_cache_after_tick,
                  'source_waypoint_lane_width': source_waypoint.lane_width,
                  'scenario_controlled_actor_percentage_before_and_after': 17.,
                  'original_percentage': source_percentage,
                  'reconstructed_percentage': target_percentage, 'tm_records': records,
                  'source_sha256': {name: hashlib.sha256(inspect.getsource(getattr(BackgroundBehavior, name)).encode()).hexdigest()
                                    for name in ('_update_road_actors', '_set_road_actor_speed',
                                                 '_is_location_behind_ego', '_set_actors_speed')},
                  'limitations': ['no world reset or simulator replay',
                                  'target provider cache is temporarily restored from the source actor',
                                  'same live ego, manually assembled synthetic behavior and road sources',
                                  'ordinary lane branch only; no lane-ending branch',
                                  'no full ScenarioRunner update, criteria or checkpoint']}
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open('x', encoding='utf-8') as stream:
            json.dump(report, stream, indent=2, allow_nan=False)
            stream.write('\n')
    finally:
        for actor in reversed(actors):
            if actor.is_alive:
                actor.destroy()
        if tm is not None:
            tm.set_synchronous_mode(False)
        world.apply_settings(original_settings)


if __name__ == '__main__':
    main()
