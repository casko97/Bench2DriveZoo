#!/usr/bin/env python3
"""Compare tick-aware ego spawning with the benchmark provider on a dedicated server."""
import argparse
import hashlib
import inspect
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from feedback_pipeline.benchmark_spawn_recipe_trace import _blueprint
from feedback_pipeline.controlled_ticking_spawn import execute_ego_spawn, project_ego_spawn
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.provider_cache_probe import capture_provider_cache
from feedback_pipeline.provider_physics_compare import compare


def synchronous_20hz(settings):
    value = settings.fixed_delta_seconds
    return (settings.synchronous_mode is True and type(value) in (int, float) and
            math.isfinite(value) and abs(value - .05) <= 1e-6)


def transform(value):
    x, y, z = value['location']
    pitch, yaw, roll = value['rotation']
    return carla.Transform(carla.Location(x=x, y=y, z=z), carla.Rotation(pitch=pitch, yaw=yaw, roll=roll))


def prepare(world, spec):
    blueprint = world.get_blueprint_library().find(spec['id'])
    for item in spec['attributes']:
        if item['modifiable']:
            blueprint.set_attribute(item['id'], item['value'])
    return _blueprint(blueprint), blueprint


def observe(world, actor):
    snapshot = world.get_snapshot().find(actor.id)
    if snapshot is None:
        raise RuntimeError('spawned actor missing from snapshot')
    pose = snapshot.get_transform()
    def vector(v):
        return [v.x, v.y, v.z]
    control = actor.get_control()
    provider = capture_provider_cache(CarlaDataProvider, [actor.id])['actors'][0]
    provider.pop('source_actor_id')
    return {'location': vector(pose.location), 'rotation': [pose.rotation.pitch, pose.rotation.yaw, pose.rotation.roll],
            'velocity': vector(snapshot.get_velocity()), 'angular_velocity': vector(snapshot.get_angular_velocity()),
            'acceleration': vector(snapshot.get_acceleration()),
            'control': {'throttle': control.throttle, 'steer': control.steer, 'brake': control.brake},
            'provider': provider, 'type': actor.type_id, 'attributes': dict(actor.attributes)}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port', type=int, required=True)
    p.add_argument('--source-trace', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    args = p.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    source_sha256 = hashlib.sha256(args.source_trace.read_bytes()).hexdigest()
    records, _, settings = read_trace(args.source_trace)
    if hashlib.sha256(args.source_trace.read_bytes()).hexdigest() != source_sha256:
        raise ValueError('source trace changed while reading')
    if (str(settings.get('map', '')).split('/')[-1] != 'Town02' or
            settings.get('synchronous_mode') is not True or
            type(settings.get('fixed_delta_seconds')) not in (int, float) or
            not math.isfinite(settings['fixed_delta_seconds']) or
            abs(settings['fixed_delta_seconds'] - .05) > 1e-6):
        raise ValueError('probe requires a synchronous 20 Hz Town02 source trace')
    plan = project_ego_spawn(records)
    client = carla.Client('localhost', args.port)
    client.set_timeout(120)
    provider_source_sha256 = hashlib.sha256(inspect.getsource(CarlaDataProvider.request_new_actor).encode('utf-8')).hexdigest()
    server_version = client.get_server_version()
    world = client.get_world()
    original = world.get_settings()
    if not synchronous_20hz(original):
        configured = world.get_settings()
        configured.synchronous_mode, configured.fixed_delta_seconds = True, .05
        world.apply_settings(configured)
    outputs = []
    try:
        for variant in ('provider', 'controlled'):
            world = client.load_world('Town02', reset_settings=False)
            if not synchronous_20hz(world.get_settings()):
                raise RuntimeError('synchronous fixed timestep not preserved')
            CarlaDataProvider.set_client(client)
            CarlaDataProvider.set_world(world)
            before = world.get_snapshot().frame
            bp_description, bp = prepare(world, plan['blueprint'])
            if bp_description != plan['blueprint']:
                raise RuntimeError('observed blueprint cannot be prepared in this world')
            spawn_point = transform(plan['request']['spawn_point'])
            if variant == 'provider':
                original_factory = CarlaDataProvider.__dict__['create_blueprint']
                try:
                    CarlaDataProvider.create_blueprint = staticmethod(lambda *a, **k: bp)
                    actor = CarlaDataProvider.request_new_actor(plan['request']['model'], spawn_point,
                        rolename='hero', autopilot=False, random_location=False, tick=True)
                finally:
                    CarlaDataProvider.create_blueprint = original_factory
                if actor is None:
                    raise RuntimeError('provider spawn failed')
            else:
                def register(actor, point):
                    CarlaDataProvider._carla_actor_pool[actor.id] = actor
                    CarlaDataProvider.register_actor(actor, transform(point))
                result = execute_ego_spawn(plan, frame=lambda: world.get_snapshot().frame,
                    prepare_blueprint=lambda expected: prepare(world, expected),
                    spawn_raw=lambda blueprint, point: world.try_spawn_actor(blueprint, transform(point)),
                    tick=world.tick, register=register)
                actor = world.get_actor(result['target_actor_id'])
            after = world.get_snapshot().frame
            if after != before + 1:
                raise RuntimeError('unexpected spawn frame advancement')
            outputs.append({'variant': variant, 'before_frame': before, 'after_frame': after,
                            'observed': observe(world, actor)})
            CarlaDataProvider.cleanup()
        compared = compare(outputs[0]['observed'], outputs[1]['observed'])
        report = {'scope': 'two isolated fresh Town02 worlds; fixed blueprint and single ego spawn only',
                  'training_ready': False, 'source_route': settings.get('scenario'), 'source_trace_sha256': source_sha256,
                  'provider_spawn_source_sha256': provider_source_sha256, 'carla_server_version': server_version,
                  'source_before_frame': plan['source_begin_frame'], 'source_after_frame': plan['source_end_frame'],
                  'observations': outputs, 'comparison': compared,
                  'attributes_equal': outputs[0]['observed']['attributes'] == outputs[1]['observed']['attributes'],
                  'limitations': ['no source scenario, traffic manager, concurrent worker or sensor state',
                                  'blueprint was preselected in both variants; benchmark RNG is not reconstructed',
                                  'matching samples do not establish benchmark replay fidelity']}
        with args.output.open('x') as out:
            json.dump(report, out, indent=2, allow_nan=False)
            out.write('\n')
        print(json.dumps({'comparison': compared, 'attributes_equal': report['attributes_equal']}))
    finally:
        CarlaDataProvider.cleanup()
        try:
            world.apply_settings(original)
        except RuntimeError:
            pass


if __name__ == '__main__':
    main()
