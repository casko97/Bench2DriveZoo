#!/usr/bin/env python3
"""Controlled same-episode restore of two manual vehicles and one road update."""
import argparse
import json
from pathlib import Path
from types import SimpleNamespace
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from srunner.scenarios.background_activity import BackgroundBehavior
from feedback_pipeline.background_road_membership_probe import capture_road_membership, restore_road_membership
from feedback_pipeline.provider_cache_probe import capture_provider_cache, restore_provider_cache
from feedback_pipeline.provider_physics_compare import compare
from scripts.probe_provider_physics_restore import observe


class CommandSink:
    def __init__(self):
        self.calls = []

    def set_desired_speed(self, actor, speed):
        self.calls.append([actor.id, speed])


def make_behavior(world, ego, waypoint):
    behavior = object.__new__(BackgroundBehavior)
    behavior._route, behavior._route_index = [waypoint], 0
    behavior._ego_wp, behavior._ego_actor = waypoint, ego
    behavior._min_radius, behavior._max_radius = 0., 100.
    behavior._scenario_junction_entry = False
    behavior._scenario_junction_entry_distance = 15.
    behavior._map, behavior._lane_width_threshold = world.get_map(), 2.25
    behavior.debug = False
    behavior._tm = CommandSink()
    return behavior


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    parser.add_argument('--suffix-frames', type=int, default=20)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    if not 1 <= args.suffix_frames <= 100:
        raise ValueError('suffix frames must be between 1 and 100')
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    world = client.get_world()
    original_settings = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode, settings.fixed_delta_seconds = True, .05
    settings.substepping, settings.max_substep_delta_time, settings.max_substeps = True, .01, 10
    settings.deterministic_ragdolls = True
    actors = []
    try:
        world.apply_settings(settings)
        world = client.load_world('Town02', reset_settings=False)
        blueprint = world.get_blueprint_library().find('vehicle.audi.tt')
        if not blueprint.has_attribute('sticky_control'):
            raise RuntimeError('vehicle lacks sticky_control attribute')
        blueprint.set_attribute('sticky_control', 'false')
        for spawn in world.get_map().get_spawn_points():
            ego = world.try_spawn_actor(blueprint, spawn)
            if ego is not None:
                actors.append(ego)
                break
        if not actors:
            raise RuntimeError('ego spawn failed')
        world.tick()
        start_waypoint = world.get_map().get_waypoint(ego.get_location())
        for distance in (35., 34., 36., 33., 37.):
            for candidate in start_waypoint.next(distance):
                transform = candidate.transform
                transform.location.z += .3
                background = world.try_spawn_actor(blueprint, transform)
                if background is not None:
                    actors.append(background)
                    break
            if len(actors) == 2:
                break
        if len(actors) != 2:
            raise RuntimeError('background spawn failed')
        world.tick()
        CarlaDataProvider._world = world
        CarlaDataProvider.register_actors(actors)
        controls = [carla.VehicleControl(throttle=.3, steer=0., brake=0.),
                    carla.VehicleControl(throttle=.2, steer=0., brake=0.)]
        for _ in range(20):
            for actor, control in zip(actors, controls):
                actor.apply_control(control)
            world.tick()
            CarlaDataProvider.on_carla_tick()
        waypoint = world.get_map().get_waypoint(CarlaDataProvider.get_location(ego))
        source = make_behavior(world, ego, waypoint)
        source._road_dict = {'probe-lane': SimpleNamespace(actors=[background])}
        source._scenario_stopped_actors, source._scenario_stopped_back_actors = [], []
        source._actors_speed_perc = {background: 50.}
        source._ego_target_speed, source._scenario_max_speed = ego.get_speed_limit(), 0
        frame = world.get_snapshot().frame
        cache = json.loads(json.dumps(capture_provider_cache(CarlaDataProvider, [a.id for a in actors]), allow_nan=False))
        road = json.loads(json.dumps(capture_road_membership(source), allow_nan=False))
        for actor in actors:
            if not actor.save_physics_checkpoint():
                raise RuntimeError('vehicle checkpoint save rejected')
        if world.get_snapshot().frame != frame:
            raise RuntimeError('world advanced during capture')

        def suffix(behavior):
            result = []
            for _ in range(args.suffix_frames):
                location = CarlaDataProvider.get_location(background)
                waypoint_now = world.get_map().get_waypoint(location)
                if waypoint_now is None or waypoint_now.lane_width < behavior._lane_width_threshold:
                    raise RuntimeError('probe requires the ordinary-width road branch')
                behavior._tm.calls.clear()
                behavior._update_road_actors()
                behavior._set_actors_speed()
                calls = list(behavior._tm.calls)
                if len(calls) != 1 or calls[0][0] != background.id:
                    raise RuntimeError('unexpected road-update speed commands')
                percentage = behavior._actors_speed_perc[background]
                for actor, control in zip(actors, controls):
                    actor.apply_control(control)
                world.tick()
                CarlaDataProvider.on_carla_tick()
                result.append({'ego': observe(world, ego), 'background': observe(world, background),
                               'road_percentage': percentage, 'desired_speed_commands': calls,
                               'actor_distance': ego.get_location().distance(background.get_location())})
            return result

        baseline = suffix(source)
        restore_frame = world.get_snapshot().frame
        for actor in actors:
            if not actor.restore_physics_checkpoint():
                raise RuntimeError('vehicle checkpoint restore rejected')
        restore_provider_cache(CarlaDataProvider, cache, {a.id: a for a in actors}, carla)
        restored = make_behavior(world, ego, waypoint)
        restore_road_membership(restored, road, {a.id: a for a in actors})
        if world.get_snapshot().frame != restore_frame:
            raise RuntimeError('world advanced during restore')
        if capture_provider_cache(CarlaDataProvider, [a.id for a in actors]) != cache:
            raise RuntimeError('provider cache differs immediately after restore')
        replay = suffix(restored)
        comparisons = []
        for expected, actual in zip(baseline, replay):
            comparisons.append({'ego': compare(expected['ego'], actual['ego']),
                                'background': compare(expected['background'], actual['background']),
                                'road_percentage_equal': expected['road_percentage'] == actual['road_percentage'],
                                'desired_speed_commands_equal': expected['desired_speed_commands'] == actual['desired_speed_commands'],
                                'actor_distance_equal': expected['actor_distance'] == actual['actor_distance']})
        def exact(row):
            return (row['ego']['exact'] and row['background']['exact'] and row['road_percentage_equal'] and
                    row['desired_speed_commands_equal'] and row['actor_distance_equal'])
        maxima = {label: {field: max(row[label]['max_absolute_difference'][field] for row in comparisons)
                           for field in comparisons[0][label]['max_absolute_difference']}
                  for label in ('ego', 'background')}
        report = {'scope': 'two manual vehicles and restricted road update, same episode; not full scenario replay',
                  'map': world.get_map().name, 'actor_ids': {'ego': ego.id, 'background': background.id},
                  'capture_frame': frame, 'restore_frame': restore_frame, 'captured_provider_cache': cache,
                  'captured_road_membership': road, 'baseline': baseline, 'replayed': replay,
                  'comparisons': comparisons, 'exact_sampled_suffix': all(exact(row) for row in comparisons),
                  'first_differing_suffix_frame': next((i + 1 for i, row in enumerate(comparisons) if not exact(row)), None),
                  'max_absolute_difference': maxima,
                  'minimum_sampled_actor_distance': min(row['actor_distance'] for row in baseline),
                  'limitations': ['manual controls and fake TM sink; desired speeds do not control vehicles',
                      'same actor IDs, same episode, fixed synthetic road behavior and waypoint',
                      'no world clock, traffic light, sensor, scenario tree, TM state or lifecycle restoration',
                      'frame checks do not provide a server-wide barrier']}
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open('x', encoding='utf-8') as stream:
            json.dump(report, stream, indent=2, allow_nan=False)
            stream.write('\n')
    finally:
        for actor in reversed(actors):
            if actor.is_alive:
                actor.destroy()
        world.apply_settings(original_settings)


if __name__ == '__main__':
    main()
