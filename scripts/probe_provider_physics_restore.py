#!/usr/bin/env python3
"""Compare a single manual vehicle and provider cache across same-episode restore."""
import argparse
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from feedback_pipeline.provider_cache_probe import capture_provider_cache, restore_provider_cache
from feedback_pipeline.provider_physics_compare import compare


def xyz(value):
    return [value.x, value.y, value.z]


def observe(world, actor):
    snap = world.get_snapshot()
    state = snap.find(actor.id)
    if state is None:
        raise RuntimeError('actor missing from world snapshot')
    transform = state.get_transform()
    control = actor.get_control()
    return {'location': xyz(transform.location),
            'rotation': [transform.rotation.pitch, transform.rotation.yaw, transform.rotation.roll],
            'velocity': xyz(state.get_velocity()), 'angular_velocity': xyz(state.get_angular_velocity()),
            'acceleration': xyz(state.get_acceleration()),
            'control': {'throttle': control.throttle, 'steer': control.steer, 'brake': control.brake},
            'provider': capture_provider_cache(CarlaDataProvider, [actor.id])['actors'][0]}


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
    actor = None
    try:
        world.apply_settings(settings)
        world = client.load_world('Town02', reset_settings=False)
        blueprint = world.get_blueprint_library().find('vehicle.audi.tt')
        if not blueprint.has_attribute('sticky_control'):
            raise RuntimeError('vehicle lacks sticky_control attribute')
        blueprint.set_attribute('sticky_control', 'false')
        for spawn in world.get_map().get_spawn_points():
            actor = world.try_spawn_actor(blueprint, spawn)
            if actor is not None:
                break
        if actor is None:
            raise RuntimeError('could not spawn probe vehicle')
        CarlaDataProvider._world = world
        CarlaDataProvider.register_actor(actor)
        control = carla.VehicleControl(throttle=.3, steer=.015, brake=0.)
        for _ in range(20):
            actor.apply_control(control)
            world.tick()
            CarlaDataProvider.on_carla_tick()
        frame = world.get_snapshot().frame
        boundary = observe(world, actor)
        cache = json.loads(json.dumps(capture_provider_cache(CarlaDataProvider, [actor.id]), allow_nan=False))
        if not actor.save_physics_checkpoint():
            raise RuntimeError('vehicle physics checkpoint save rejected')
        if world.get_snapshot().frame != frame:
            raise RuntimeError('world advanced during capture')
        baseline = []
        for _ in range(args.suffix_frames):
            actor.apply_control(control)
            world.tick()
            CarlaDataProvider.on_carla_tick()
            baseline.append(observe(world, actor))
        before_restore_frame = world.get_snapshot().frame
        if not actor.restore_physics_checkpoint():
            raise RuntimeError('vehicle physics checkpoint restore rejected')
        restore_provider_cache(CarlaDataProvider, cache, {actor.id: actor}, carla)
        if world.get_snapshot().frame != before_restore_frame:
            raise RuntimeError('world advanced during restore')
        restored_cache = capture_provider_cache(CarlaDataProvider, [actor.id])
        if restored_cache != cache:
            raise RuntimeError('provider cache differs immediately after restore')
        replay = []
        for _ in range(args.suffix_frames):
            actor.apply_control(control)
            world.tick()
            CarlaDataProvider.on_carla_tick()
            replay.append(observe(world, actor))
        comparisons = [compare(a, b) for a, b in zip(baseline, replay)]
        errors = {field: max(row['max_absolute_difference'][field] for row in comparisons)
                  for field in comparisons[0]['max_absolute_difference']}
        report = {'scope': 'one manual vehicle, same episode, sampled suffix; not full simulator replay',
                  'map': world.get_map().name, 'actor_id': actor.id, 'capture_frame': frame,
                  'restore_frame': before_restore_frame, 'boundary': boundary, 'captured_cache': cache,
                  'immediate_restored_cache': restored_cache, 'baseline': baseline, 'replayed': replay,
                  'comparisons': comparisons, 'exact_sampled_suffix': all(row['exact'] for row in comparisons),
                  'first_differing_suffix_frame': next((i + 1 for i, row in enumerate(comparisons)
                                                        if not row['exact']), None),
                  'max_absolute_difference': errors,
                  'limitations': ['single same-episode manual actor; no Traffic Manager or ScenarioRunner behavior',
                                  'world time, traffic lights, map props, sensors and contacts are not restored',
                                  'provider getters are not locked and frame checks are not a server-wide barrier',
                                  'physics cache restoration and command equality do not guarantee other scenarios']}
        if not all(math.isfinite(value) for value in errors.values()):
            raise RuntimeError('non-finite comparison')
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open('x', encoding='utf-8') as stream:
            json.dump(report, stream, indent=2, allow_nan=False)
            stream.write('\n')
    finally:
        if actor is not None and actor.is_alive:
            actor.destroy()
        world.apply_settings(original_settings)


if __name__ == '__main__':
    main()
