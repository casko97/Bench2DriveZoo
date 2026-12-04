#!/usr/bin/env python3
"""Recreate one observed provider batch in a fresh, dedicated CARLA episode."""
import argparse
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from feedback_pipeline.benchmark_provider_batch_fix_trace import ProviderBatchFixTrace
from feedback_pipeline.benchmark_provider_trace import ProviderMutationTrace
from feedback_pipeline.controlled_batch_replay import project, attribute_text
from feedback_pipeline.provider_batch_fix import command_pairs, install


def vector(v):
    return [v.x, v.y, v.z]


def sample(actor):
    transform = actor.get_transform()
    return {'location': vector(transform.location),
            'rotation': [transform.rotation.pitch, transform.rotation.yaw, transform.rotation.roll],
            'velocity': vector(actor.get_velocity()), 'acceleration': vector(actor.get_acceleration()),
            'angular_velocity': vector(actor.get_angular_velocity())}


def to_transform(item):
    x, y, z = item['location']
    pitch, yaw, roll = item['rotation']
    return carla.Transform(carla.Location(x=x, y=y, z=z), carla.Rotation(pitch=pitch, yaw=yaw, roll=roll))


def make_commands(world, recipe, observer):
    batch = []
    for item in recipe['commands']:
        details = item['blueprint']
        blueprint = world.get_blueprint_library().find(details['id'])
        for attribute in details['attributes']['items']:
            if attribute['is_modifiable']:
                blueprint.set_attribute(attribute['id'], attribute_text(attribute))
        actual = observer.blueprint(blueprint, details['autopilot'], details['traffic_manager_port'])
        # Attribute enumeration order is not a replay requirement.
        expected = {a['id']: a for a in details['attributes']['items']}
        observed = {a['id']: a for a in actual['attributes']['items']} if actual else None
        if actual is None or actual['attributes']['truncated'] or observed != expected:
            raise RuntimeError('blueprint attributes do not round-trip')
        batch.append(carla.command.SpawnActor(blueprint, to_transform(item['transform'])).then(
            carla.command.SetAutopilot(carla.command.FutureActor, False, details['traffic_manager_port'])))
    return batch


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port', type=int, required=True)
    p.add_argument('--tm-port', type=int, required=True)
    p.add_argument('--output-dir', type=Path, required=True)
    p.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    args = p.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=False)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    settings = client.get_world().get_settings()
    tm, world, blocker, blocker2 = None, None, None, None
    report = {'scope': 'controlled manual partial batch and continuation', 'failure': None,
              'limitations': ['no sensors, scenario worker, TM-controlled actor, policy, or collision continuation',
                  'blocker and world setup are scripted rather than reconstructed from a benchmark journal',
                  'observed physics is a sample, not a complete simulator state',
                  'recorded float attribute conversion may not preserve original textual representation',
                  'same-frame checks do not exclude an external client']}
    try:
        initial = client.get_world().get_settings()
        initial.synchronous_mode, initial.fixed_delta_seconds = True, .05
        client.get_world().apply_settings(initial)
        records = []
        class Sink:
            def emit(self, kind, **fields):
                records.append({'kind': kind, **fields})
        def context():
            snap = world.get_snapshot()
            return {'frame': snap.frame, 'elapsed_seconds': snap.timestamp.elapsed_seconds}
        provider_trace = ProviderMutationTrace(Sink(), context)
        observer = ProviderBatchFixTrace(Sink(), context, provider_trace.current_call_id)
        report['source_hashes'] = install(CarlaDataProvider, carla, observer)
        provider_trace.install(CarlaDataProvider)

        def setup():
            nonlocal world, tm
            world = client.load_world('Town02', reset_settings=False)
            tm = client.get_trafficmanager(args.tm_port)
            tm.set_synchronous_mode(True)
            tm.set_random_device_seed(0)
            CarlaDataProvider.set_client(client)
            CarlaDataProvider.set_world(world)
            CarlaDataProvider.set_traffic_manager_port(args.tm_port)
            points = world.get_map().get_spawn_points()
            blocked = points[0]
            free = next(point for point in points[1:] if point.location.distance(blocked.location) > 40)
            blocker = world.try_spawn_actor(world.get_blueprint_library().find('vehicle.audi.tt'), blocked)
            if blocker is None:
                raise RuntimeError('could not spawn blocker')
            world.tick()
            return blocked, free, blocker

        blocked, free, blocker = setup()
        source_episode = world.id
        source_actors = CarlaDataProvider.request_new_batch_actors(
            'vehicle.audi.tt', 2, [blocked, free], autopilot=False, random_location=False,
            rolename='background', tick=False)
        begins = [r for r in records if r['kind'] == 'provider_batch_fix_begin']
        ends = [r for r in records if r['kind'] == 'provider_batch_fix_end']
        if len(begins) != 1 or len(ends) != 1 or any(r['kind'] == 'trace_error' for r in records):
            raise RuntimeError('source batch trace is incomplete')
        recipe = project(begins[0], ends[0])
        if not recipe['commands'][0]['expected_error'] or recipe['commands'][1]['expected_error'] or len(source_actors) != 1:
            raise RuntimeError('source did not produce the intended partial batch')
        source_cache = vector(CarlaDataProvider.get_location(source_actors[0]))
        if source_cache != recipe['commands'][1]['transform']['location']:
            raise RuntimeError('source provider registration does not match successful command')
        for name, value in (('source_trace.json', records), ('recipe.json', recipe)):
            (args.output_dir / name).write_text(json.dumps(value, indent=2, allow_nan=False) + '\n')
        source = []
        for i in range(40):
            source_actors[0].apply_control(carla.VehicleControl(throttle=.3 if i < 30 else 0., brake=0.))
            world.tick()
            source.append({'blocker': sample(blocker), 'vehicle': sample(source_actors[0])})
        source_id = source_actors[0].id
        (args.output_dir / 'source_samples.json').write_text(json.dumps(source, indent=2, allow_nan=False) + '\n')
        CarlaDataProvider.cleanup()
        blocker.destroy()
        tm.set_synchronous_mode(False)
        blocked2, free2, blocker2 = setup()
        if world.id == source_episode:
            raise RuntimeError('world did not reload')
        batch = make_commands(world, recipe, observer)
        responses = client.apply_batch_sync(batch, False)
        actual_errors = [r.error for r in responses]
        if actual_errors != [c['expected_error'] for c in recipe['commands']]:
            raise RuntimeError('reconstructed batch responses differ')
        actors = list(world.get_actors([r.actor_id for r in responses if not r.error]))
        pairs = command_pairs(batch, responses, actors)
        for actor, command in pairs:
            CarlaDataProvider._carla_actor_pool[actor.id] = actor
            CarlaDataProvider.register_actor(actor, command.transform)
        if len(actors) != 1:
            raise RuntimeError('unexpected reconstructed actor count')
        replay_cache = vector(CarlaDataProvider.get_location(actors[0]))
        if replay_cache != source_cache:
            raise RuntimeError('reconstructed provider registration differs')
        replay = []
        for i in range(40):
            actors[0].apply_control(carla.VehicleControl(throttle=.3 if i < 30 else 0., brake=0.))
            world.tick()
            replay.append({'blocker': sample(blocker2), 'vehicle': sample(actors[0])})
        fields = ('location', 'rotation', 'velocity', 'acceleration', 'angular_velocity')
        differences = {label: {field: max(abs(a[label][field][i] - b[label][field][i])
                    for a, b in zip(source, replay) for i in range(3)) for field in fields}
                    for label in ('blocker', 'vehicle')}
        report.update(source_episode=source_episode, replay_episode=world.id,
                      source_actor_id=source_id, replay_actor_id=actors[0].id,
                      source_errors=[c['expected_error'] for c in recipe['commands']], replay_errors=actual_errors,
                      source_provider_location=source_cache, replay_provider_location=replay_cache,
                      ticks=len(source), sampled_exact=source == replay,
                      first_difference=next((i + 1 for i, (a, b) in enumerate(zip(source, replay)) if a != b), None),
                      max_absolute_differences=differences,
                      vehicle_displacement_m=math.dist(source[0]['vehicle']['location'], source[-1]['vehicle']['location']))
        (args.output_dir / 'replay_samples.json').write_text(json.dumps(replay, indent=2, allow_nan=False) + '\n')
    except Exception as exc:
        report['failure'] = {'type': type(exc).__name__, 'message': str(exc)}
        raise
    finally:
        try:
            CarlaDataProvider.cleanup()
            if blocker is not None and blocker.is_alive:
                blocker.destroy()
            if blocker2 is not None and blocker2.is_alive:
                blocker2.destroy()
            if tm is not None:
                tm.set_synchronous_mode(False)
            client.get_world().apply_settings(settings)
        finally:
            (args.output_dir / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
