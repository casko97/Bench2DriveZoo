#!/usr/bin/env python3
"""Compare ScenarioTriggerer decisions using a live CARLA actor and provider cache."""
import argparse
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla
import py_trees
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from srunner.scenariomanager.scenarioatomics.atomic_behaviors import ScenarioTriggerer
from feedback_pipeline.scenario_triggerer_checkpoint import capture_triggerer, restore_triggerer


def point(value):
    return [float(value.x), float(value.y), float(value.z)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(180)
    world = client.get_world()
    original_settings = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode, settings.fixed_delta_seconds = True, .05
    actor = None
    try:
        world.apply_settings(settings)
        world = client.load_world('Town02', reset_settings=False)
        CarlaDataProvider.set_world(world)
        blueprint = world.get_blueprint_library().find('vehicle.audi.tt')
        for spawn in world.get_map().get_spawn_points():
            actor = world.try_spawn_actor(blueprint, spawn)
            if actor is not None:
                break
        if actor is None:
            raise RuntimeError('could not spawn probe actor')
        actor.set_simulate_physics(False)
        CarlaDataProvider.register_actor(actor)
        world.tick()
        CarlaDataProvider.on_carla_tick()
        waypoint = world.get_map().get_waypoint(CarlaDataProvider.get_location(actor))
        if waypoint is None:
            raise RuntimeError('could not find a road waypoint')
        waypoints = [waypoint]
        for _ in range(8):
            options = waypoints[-1].next(5.0)
            if not options:
                raise RuntimeError('probe lane did not provide nine forward waypoints')
            same_lane = [w for w in options if w.road_id == waypoints[-1].road_id and w.lane_id == waypoints[-1].lane_id]
            waypoints.append((same_lane or options)[0])
        route = [(waypoint.transform, None) for waypoint in waypoints]
        names = ['feedback_live_trigger_a', 'feedback_live_trigger_b', 'feedback_live_trigger_c']
        registry = [(name, waypoints[index].transform.location) for name, index in zip(names, (2, 5, 7))]
        board = py_trees.blackboard.Blackboard()
        for name in names:
            board.set(name, False)
        source = ScenarioTriggerer(actor, route, list(registry), 2.0)

        def place(index):
            transform = waypoints[index].transform
            loc = transform.location
            actor.set_transform(carla.Transform(carla.Location(x=loc.x, y=loc.y, z=loc.z + .5), transform.rotation))
            frame = world.tick()
            CarlaDataProvider.on_carla_tick()
            return frame, CarlaDataProvider.get_location(actor)

        for index in (0, 1, 2):
            place(index)
            source.update()
        if source._triggered_scenarios != [names[0]]:
            raise RuntimeError('prefix did not trigger only the first scenario')
        board.set(names[0], False)
        saved = capture_triggerer(source, board)
        indices = (2, 3, 4, 5, 6, 7, 8)

        def continuation(node):
            observations = []
            for index in indices:
                frame, position = place(index)
                status = str(node.update())
                observations.append({'index': index, 'frame': frame, 'provider_location': point(position),
                                     'status': status, 'triggerer_state': capture_triggerer(node, board)})
            return observations

        original = continuation(source)
        target = ScenarioTriggerer(actor, route, list(registry), 2.0)
        place(2)
        restore_triggerer(target, board, saved)
        reconstructed = continuation(target)
        comparisons = []
        for left, right in zip(original, reconstructed):
            distance = math.dist(left['provider_location'], right['provider_location'])
            comparisons.append({'index': left['index'], 'provider_location_error_m': distance,
                'status_equal': left['status'] == right['status'],
                'triggerer_state_equal': left['triggerer_state'] == right['triggerer_state']})
        matched = (all(item['provider_location_error_m'] <= 1e-4 and item['status_equal'] and
                       item['triggerer_state_equal'] for item in comparisons) and
                   original[0]['triggerer_state']['blackboard'][names[0]] is False and
                   original[-1]['triggerer_state']['blackboard'][names[1]] is True and
                   original[-1]['triggerer_state']['blackboard'][names[2]] is True)
        report = {'scope': 'controlled live actor and ScenarioTriggerer; no world checkpoint or replay',
                  'map': world.get_map().name, 'actor_id': actor.id, 'actor_physics_enabled': False,
                  'snapshot': saved, 'original': original, 'restored': reconstructed,
                  'comparisons': comparisons, 'matched': matched,
                  'limitations': ['same actor teleported along sampled waypoints',
                      'same live world, no world reload or checkpoint restoration',
                      'source and restored calls execute separately with shared global blackboard',
                      'no active ScenarioRunner worker or behavior tree; provider cache refreshed per tick',
                      'no moving-vehicle physics, sensors, traffic manager or collision comparison']}
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open('x', encoding='utf-8') as stream:
            json.dump(report, stream, indent=2, allow_nan=False)
            stream.write('\n')
        if not matched:
            raise RuntimeError('live triggerer continuations differed; see report')
        print('Matched {} live-provider triggerer observations; report: {}'.format(len(comparisons), args.output))
    finally:
        if actor is not None and actor.is_alive:
            actor.destroy()
        CarlaDataProvider.cleanup()
        world.apply_settings(original_settings)


if __name__ == '__main__':
    main()
