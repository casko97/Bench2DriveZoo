#!/usr/bin/env python3
"""Compare a fresh isolated walker against the observed crossing trajectory."""
import argparse
import json
import logging
import math
import subprocess
import tempfile
from pathlib import Path

import carla


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--observation', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--port', type=int, default=2000)
    p.add_argument('--frames', type=int, default=40)
    p.add_argument('--moving-anchor-offset', type=int, default=0)
    p.add_argument('--native-velocity-rpc', type=Path)
    p.add_argument('--node-inventory', type=Path)
    p.add_argument('--real-sequence', action='store_true', help='tick the actual crossing sequence around the walker')
    args = p.parse_args()
    if args.frames < 1 or args.moving_anchor_offset < 0:
        raise ValueError('frames must be positive and anchor offset nonnegative')
    if args.moving_anchor_offset and args.native_velocity_rpc is None:
        raise ValueError('moving anchor requires the experimental native velocity helper')
    if args.node_inventory is not None and not args.moving_anchor_offset:
        raise ValueError('node inventory requires a moving anchor')
    if args.real_sequence and args.node_inventory is None:
        raise ValueError('real sequence requires a node inventory')
    data = json.loads(args.observation.read_text())
    if data['schema'] != 'feedback-crossing-walker-observation-v1' or data['replayable'] is not False:
        raise ValueError('unsupported observation')
    control = data['control_calls'][0]['begin']
    source_frame = control['frame']
    samples = {s['frame']: s['actor'] for s in data['samples']}
    if any(n not in samples for n in range(source_frame, source_frame + args.moving_anchor_offset + args.frames + 1)):
        raise ValueError('source trajectory is incomplete')
    client = carla.Client('localhost', args.port)
    client.set_timeout(120)
    world = client.get_world()
    if world.get_map().name.split('/')[-1] != 'Town02':
        raise ValueError('dedicated server must already be on Town02')
    settings = world.get_settings()
    if not settings.synchronous_mode or abs(settings.fixed_delta_seconds - .05) > 1e-8:
        raise ValueError('dedicated server must be synchronous at 20 Hz')
    pose = samples[source_frame]['transform']
    x, y, z = pose['location']
    pitch, yaw, roll = pose['rotation']
    transform = carla.Transform(carla.Location(x=x, y=y, z=z), carla.Rotation(pitch=pitch, yaw=yaw, roll=roll))
    walker = world.try_spawn_actor(world.get_blueprint_library().find(data['actor_type']), transform)
    if walker is None:
        raise RuntimeError('walker spawn failed')
    try:
        value = control['control']
        direction = carla.Vector3D(*value['direction'])
        walker.apply_control(carla.WalkerControl(direction=direction, speed=value['speed'], jump=value['jump']))
        anchor_comparison = None
        if args.moving_anchor_offset:
            for _ in range(args.moving_anchor_offset):
                world.tick()
            anchor = walker.get_transform()
            anchor_velocity = walker.get_velocity()
            source_anchor = samples[source_frame + args.moving_anchor_offset]
            anchor_comparison = {
                'source_frame': source_frame + args.moving_anchor_offset,
                'position_error_m': math.dist([anchor.location.x, anchor.location.y, anchor.location.z],
                                              source_anchor['transform']['location']),
                'velocity_error_mps': math.dist([anchor_velocity.x, anchor_velocity.y, anchor_velocity.z],
                                               source_anchor['velocity'])}
            with tempfile.TemporaryDirectory(prefix='walker-velocity-') as tmp:
                velocity_path = str(Path(tmp) / 'velocity.msgpack')
                subprocess.run([str(args.native_velocity_rpc), str(args.port), 'capture', str(walker.id), velocity_path], check=True)
                if not walker.destroy():
                    raise RuntimeError('source walker destruction failed')
                walker = world.try_spawn_actor(world.get_blueprint_library().find(data['actor_type']), anchor)
                if walker is None:
                    raise RuntimeError('moving-anchor walker spawn failed')
                walker.apply_control(carla.WalkerControl(direction=direction, speed=value['speed'], jump=value['jump']))
                subprocess.run([str(args.native_velocity_rpc), str(args.port), 'restore', str(walker.id), velocity_path], check=True)
            source_frame += args.moving_anchor_offset
        node = None
        sequence = None
        if args.node_inventory is not None:
            import py_trees
            from srunner.scenariomanager.scenarioatomics.atomic_behaviors import KeepVelocity
            from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
            from srunner.scenariomanager.timer import GameTime
            from feedback_pipeline.walker_behavior_restore import select_running_walker_state, restore_running_walker
            inventory = json.loads(args.node_inventory.read_text())
            source = select_running_walker_state(inventory, data['actor_id'], source_frame)
            state = source['state']
            limit = lambda v: float('inf') if v == 'unbounded' else v
            if args.real_sequence:
                from types import SimpleNamespace
                from srunner.scenarios.object_crash_vehicle import DynamicObjectCrossing
                from feedback_pipeline.crossing_sequence_restore import resume_crossing_sequence
                if state['duration'] == 'unbounded' or state['target_distance'] == 'unbounded':
                    raise ValueError('crossing sequence requires bounded walker behavior')
                waypoint = world.get_map().get_waypoint(walker.get_location())
                CarlaDataProvider.get_world = staticmethod(lambda: world)
                CarlaDataProvider.get_map = staticmethod(world.get_map)
                scenario = SimpleNamespace(route_mode=True, _distance=12., other_actors=[walker, None],
                    _adversary_transform=walker.get_transform(), _collision_wp=waypoint, ego_vehicles=[None],
                    _reaction_time=2.1, _min_trigger_dist=6., _collision_dist=state['target_distance']/2,
                    _adversary_speed=state['target_velocity'], _ego_end_distance=40.)
                sequence = DynamicObjectCrossing._create_behavior(scenario)
                node = sequence.children[4]
            else:
                node = object.__new__(KeepVelocity)
                node.__dict__.update(_actor=walker, _type='walker', status=py_trees.common.Status.INVALID,
                    _distance=0, _start_time=0, _location=None, _target_velocity=state['target_velocity'],
                    _forced_speed=state['forced_speed'], _duration=limit(state['duration']),
                    _target_distance=limit(state['target_distance']), _control=carla.WalkerControl(),
                    logger=logging.getLogger('live-walker-behavior'))
            restore_running_walker(node, state, source_game_time=source['source_game_time'],
                target_game_time=source['source_game_time'], source_actor_id=data['actor_id'], target_actor=walker,
                location_factory=lambda *v: carla.Location(*v),
                control_factory=lambda d, v, j: carla.WalkerControl(direction=carla.Vector3D(*d), speed=v, jump=j))
            if sequence is not None:
                parent = source['path'][:-1]
                rows = sorted((n for n in inventory['nodes'] if len(n['path']) == len(parent)+1 and
                               n['path'][:-1] == parent), key=lambda n: n['path'][-1])
                resume_crossing_sequence(sequence, rows, node)
        observations = []
        for offset in range(1, args.frames + 1):
            world.tick()
            location, velocity = walker.get_location(), walker.get_velocity()
            target = samples[source_frame + offset]
            pos, vel = [location.x, location.y, location.z], [velocity.x, velocity.y, velocity.z]
            node_status = None
            if node is not None:
                CarlaDataProvider.get_location = staticmethod(lambda _a, loc=location: loc)
                GameTime.get_time = staticmethod(lambda t=source['source_game_time'] + offset * .05: t)
                if sequence is None:
                    node_status = node.update().name
                else:
                    list(sequence.tick())
                    node_status = node.status.name
            observations.append({'offset': offset, 'position': pos, 'velocity': vel, 'node_status': node_status,
                'position_error_m': math.dist(pos, target['transform']['location']),
                'velocity_error_mps': math.dist(vel, target['velocity'])})
            if node_status is not None and node_status != 'RUNNING':
                break
        report = {'source_frame': source_frame, 'samples': observations,
                  'max_position_error_m': max(r['position_error_m'] for r in observations),
                  'max_velocity_error_mps': max(r['velocity_error_mps'] for r in observations),
                  'moving_anchor_offset': args.moving_anchor_offset, 'anchor_comparison': anchor_comparison,
                  'real_sequence': args.real_sequence,
                  'training_ready': False,
                  'scope': 'isolated walker; scenario, traffic, contacts and hidden state not reconstructed'}
        args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
        print('max position error {:.6f} m'.format(report['max_position_error_m']))
    finally:
        if walker is not None and walker.is_alive:
            walker.destroy()


if __name__ == '__main__':
    main()
