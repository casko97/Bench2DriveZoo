#!/usr/bin/env python3
"""Test a moving walker alongside same-episode reactive TM branching.

Requires a dedicated development server with the experimental TM Python API.
The checkpoint is volatile and valid only for the same episode and actors.
"""
import argparse
import math
from pathlib import Path
from types import SimpleNamespace

import carla
import checkpoint_fixed_props as fixed_props
import checkpoint_scenario_bundle as common
from feedback_pipeline.diagnostic_tm_walker_checkpoint import DiagnosticTrafficWalkerCheckpoint
from feedback_pipeline.scenario_tree_state_observation import _observe_benchmark_partial
from feedback_pipeline.walker_behavior_restore import restore_running_walker
from feedback_pipeline.crossing_sequence_restore import EXPECTED, resume_crossing_sequence
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from srunner.scenariomanager.timer import GameTime
from srunner.scenarios.object_crash_vehicle import DynamicObjectCrossing
import multi_vehicle_physics_checkpoint as multi
import vehicle_physics_checkpoint as single


def record_step(client, world, actors, expert_control, walker=None, behavior=None):
    states = multi.step(client, world, actors, {'expert': expert_control})
    if behavior is not None:
        CarlaDataProvider.on_carla_tick()
        GameTime.on_carla_tick(world.get_snapshot().timestamp)
        behavior.tick_once()
        if behavior.status.name != 'RUNNING':
            raise RuntimeError('walker behavior stopped: status={} distance={} start={} now={}'.format(
                behavior.status, behavior._distance, behavior._start_time, GameTime.get_time()))
    control = actors['traffic'].get_control()
    distance = math.dist(states['expert']['location'], states['traffic']['location'])
    if distance < 6.0:
        raise RuntimeError('stopped before a close vehicle approach (center distance below 6 m)')
    result = {'states': states, 'traffic_control': {key: getattr(control, key) for key in common.CONTROL_FIELDS},
              'center_distance_m': distance}
    if walker is not None:
        result['walker'] = single.sample(world, walker)
    if behavior is not None:
        result['crossing_node'] = _observe_benchmark_partial(behavior.children[4], 'walker_keep_velocity')
    return result


def crossing_sequence(world, walker, ego):
    """Build the real route-mode crossing tree with a long diagnostic crossing."""
    spec = SimpleNamespace(route_mode=True, _distance=12., other_actors=[walker, None],
                           _adversary_transform=walker.get_transform(),
                           _collision_wp=world.get_map().get_waypoint(walker.get_location()),
                           ego_vehicles=[ego], _reaction_time=2.1, _min_trigger_dist=6.,
                           _collision_dist=50., _adversary_speed=1., _ego_end_distance=40.)
    tree = DynamicObjectCrossing._create_behavior(spec)
    return tree, tree.children[4]


def observed_running_children():
    return [{'name': name, 'type': kind,
             'status': 'SUCCESS' if i < 4 else ('RUNNING' if i == 4 else 'INVALID')}
            for i, (name, kind) in enumerate(EXPECTED)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--map', default='Town01', choices=('Town01', 'Town02'))
    parser.add_argument('--port', type=int, default=36000)
    parser.add_argument('--tm-port', type=int, default=8600)
    parser.add_argument('--seed', type=int, default=17)
    parser.add_argument('--timeout', type=float, default=360)
    parser.add_argument('--walker-helper', required=True)
    args = parser.parse_args()
    if Path(args.output).exists():
        raise FileExistsError(args.output)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(args.timeout)
    original_settings = client.get_world().get_settings()
    world, tm, actors, walker = None, None, {}, None
    report = {'scope': 'controlled same-episode TM and resumed crossing sequence; not a scenario checkpoint',
              'map': args.map, 'tm_seed': args.seed, 'branches': {}, 'failure': None}
    try:
        world = single.load_world(client, args.map)
        guard = fixed_props.prepare(client, world)
        spawn = world.get_map().get_spawn_points()[0]
        yaw = math.radians(spawn.rotation.yaw)
        lead = {'x': spawn.location.x + 18.0 * math.cos(yaw),
                'y': spawn.location.y + 18.0 * math.sin(yaw), 'z': spawn.location.z,
                'pitch': spawn.rotation.pitch, 'yaw': spawn.rotation.yaw, 'roll': spawn.rotation.roll}
        specs = [{'id': 'expert', 'blueprint': 'vehicle.lincoln.mkz_2020', 'transform': lead},
                 {'id': 'traffic', 'blueprint': 'vehicle.lincoln.mkz_2020', 'spawn_index': 0,
                  'controller': 'traffic_manager'}]
        actors = multi.spawn_actors(world, specs)
        tm = multi.setup_traffic_manager(client, actors, specs, args.tm_port, args.seed)
        tm.auto_lane_change(actors['traffic'], False)
        tm.distance_to_leading_vehicle(actors['traffic'], 6.0)
        for _ in range(60):
            record_step(client, world, actors, {'brake': 1.0})
        # A manually controlled pedestrian crosses a nearby section of road.
        # This is deliberately separate from ScenarioRunner's behavior tree.
        for lateral in (5.0, -5.0, 7.0, -7.0, 10.0, -10.0):
            transform = carla.Transform(
                carla.Location(x=lead['x'] - lateral * math.sin(yaw),
                               y=lead['y'] + lateral * math.cos(yaw), z=lead['z'] + 0.5),
                carla.Rotation(yaw=lead['yaw'] - 90.0))
            walker = world.try_spawn_actor(world.get_blueprint_library().find('walker.pedestrian.0001'), transform)
            if walker is not None:
                break
        if walker is None:
            raise RuntimeError('walker spawn failed')
        # Publish the spawned actor in a world snapshot before seeding the
        # provider cache. Otherwise the first cached transform can be the
        # default origin, producing a spurious distance jump on the next tick.
        for _ in range(5):
            record_step(client, world, actors, {'brake': 1.0}, walker)
        CarlaDataProvider.set_client(client)
        CarlaDataProvider.set_world(world)
        CarlaDataProvider.register_actor(walker)
        GameTime.restart()
        GameTime.on_carla_tick(world.get_snapshot().timestamp)
        CarlaDataProvider.on_carla_tick()
        behavior, node = crossing_sequence(world, walker, actors['expert'])
        node.tick_once()
        resume_crossing_sequence(behavior, observed_running_children(), node)
        for _ in range(5):
            record_step(client, world, actors, {'brake': 1.0}, walker, behavior)
        spawn_transform = {'x': transform.location.x, 'y': transform.location.y, 'z': transform.location.z,
                           'pitch': transform.rotation.pitch, 'yaw': transform.rotation.yaw, 'roll': transform.rotation.roll}
        report['walker_spawn_transform'] = spawn_transform
        checkpoint = DiagnosticTrafficWalkerCheckpoint(client, world, tm, actors, guard, walker,
                                                       spawn_transform, args.walker_helper, args.port)
        frame = checkpoint.capture()
        node_state = _observe_benchmark_partial(node, 'walker_keep_velocity')
        node_time = GameTime.get_time()
        report['walker_node_checkpoint'] = node_state
        report['checkpoint_frame'] = frame
        report['checkpoint_state'] = {label: single.sample(world, actor) for label, actor in actors.items()}
        for index, (name, command) in enumerate((('hold', {'brake': 1.0}), ('move', {'throttle': 0.4}),
                                                  ('move_repeat', {'throttle': 0.4}), ('hold_repeat', {'brake': 1.0}))):
            if index:
                checkpoint.restore()
                behavior, node = crossing_sequence(world, walker, actors['expert'])
                restore_running_walker(
                    node, node_state, source_game_time=node_time, target_game_time=GameTime.get_time(),
                    source_actor_id=walker.id, target_actor=walker,
                    location_factory=lambda *v: carla.Location(*v),
                    control_factory=lambda d, v, j: carla.WalkerControl(
                        direction=carla.Vector3D(*d), speed=v, jump=j))
                resume_crossing_sequence(behavior, observed_running_children(), node)
            report['branches'][name] = [record_step(client, world, actors, command, walker, behavior)
                                        for _ in range(120)]
        hold, move = report['branches']['hold'], report['branches']['move']
        control_fields = ('throttle', 'brake', 'steer')
        report['max_traffic_control_difference'] = max(
            abs(a['traffic_control'][field] - b['traffic_control'][field])
            for a, b in zip(hold, move) for field in control_fields)
        report['max_traffic_position_difference_m'] = max(
            math.dist(a['states']['traffic']['location'], b['states']['traffic']['location']) for a, b in zip(hold, move))
        report['min_center_distance_m'] = min(frame['center_distance_m'] for branch in report['branches'].values() for frame in branch)
        report['repeat_max_position_error_m'] = {name: max(
            math.dist(a['states']['traffic']['location'], b['states']['traffic']['location'])
            for a, b in zip(report['branches'][name], report['branches'][name + '_repeat'])) for name in ('hold', 'move')}
        report['repeat_max_control_error'] = {name: max(
            abs(a['traffic_control'][field] - b['traffic_control'][field])
            for a, b in zip(report['branches'][name], report['branches'][name + '_repeat']) for field in control_fields)
            for name in ('hold', 'move')}
        report['walker_repeat_max_position_error_m'] = {name: max(
            math.dist(a['walker']['location'], b['walker']['location'])
            for a, b in zip(report['branches'][name], report['branches'][name + '_repeat']))
            for name in ('hold', 'move')}
        report['node_repeat_max_distance_error_m'] = {name: max(
            abs(a['crossing_node']['distance'] - b['crossing_node']['distance'])
            for a, b in zip(report['branches'][name], report['branches'][name + '_repeat']))
            for name in ('hold', 'move')}
        report['max_expert_position_difference_m'] = max(
            math.dist(a['states']['expert']['location'], b['states']['expert']['location']) for a, b in zip(hold, move))
        repeat_noise = max(report['repeat_max_control_error'].values())
        report['observed_reaction'] = (report['max_expert_position_difference_m'] > 1.0 and
                                       report['max_traffic_control_difference'] > max(0.01, 2.0 * repeat_noise))
        fixed_props.validate_current(world, guard, ())
        print('TM observed reaction: {}; max control difference {:.4f}; repeat errors {}'.format(
            report['observed_reaction'], report['max_traffic_control_difference'], report['repeat_max_position_error_m']))
        return 0 if report['observed_reaction'] else 1
    except Exception as exc:
        report['failure'] = {'type': type(exc).__name__, 'message': str(exc)}
        raise
    finally:
        try:
            if tm is not None:
                if 'traffic' in actors:
                    actors['traffic'].set_autopilot(False, args.tm_port)
                tm.set_synchronous_mode(False)
            if walker is not None:
                CarlaDataProvider.cleanup()
                walker.destroy()
            for actor in actors.values():
                actor.destroy()
            client.get_world().apply_settings(original_settings)
        finally:
            common.atomic_create(args.output, report)


if __name__ == '__main__':
    raise SystemExit(main())
