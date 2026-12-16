#!/usr/bin/env python3
"""Exercise one source batch against explicit blockers in a dedicated CARLA world."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla
from feedback_pipeline.benchmark_failed_spawn_batch import (project_failed_spawn_batch,
    execute_failed_spawn_batch, build_carla_spawn)
from feedback_pipeline.benchmark_trace_compare import read_trace


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--trace', type=Path, required=True)
    p.add_argument('--envelope', type=Path, required=True)
    p.add_argument('--port', type=int, required=True)
    p.add_argument('--tm-port', type=int, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--height-probe', action='store_true',
                   help='also try raised spawn transforms and remove any successful actors')
    p.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    args = p.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    digest = hashlib.sha256(args.trace.read_bytes()).hexdigest()
    envelope = json.loads(args.envelope.read_text())
    records, _, _ = read_trace(args.trace)
    if (envelope.get('schema') != 'benchmark-observed-failed-spawn-batch-envelope-v1' or
            envelope.get('source_trace_sha256') != digest or
            hashlib.sha256(args.trace.read_bytes()).hexdigest() != digest):
        raise ValueError('trace binding mismatch')
    plan = envelope['plan']
    begins = [r for r in records if r.get('kind') == 'batch_rpc_begin' and r.get('call_id') == plan['source_call_id']]
    ends = [r for r in records if r.get('kind') == 'batch_rpc_end' and r.get('call_id') == plan['source_call_id']]
    if len(begins) != 1 or len(ends) != 1 or project_failed_spawn_batch(begins[0], ends[0]) != plan:
        raise ValueError('plan does not match trace')
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    world = client.get_world()
    settings = world.get_settings()
    settings.synchronous_mode, settings.fixed_delta_seconds = True, .05
    world.apply_settings(settings)
    world = client.load_world('Town02', reset_settings=False)
    tm = client.get_trafficmanager(args.tm_port)
    tm.set_synchronous_mode(True)
    tm.set_random_device_seed(0)
    library = world.get_blueprint_library()
    blockers, statuses, actual_responses = [], [], []
    result = {'scope': 'controlled artificial blockers; not the source scene or benchmark reconstruction',
              'source_trace_sha256': digest, 'training_ready': False,
              'limitations': ['blockers do not recreate source actors or their physics',
                              'hidden simulator, provider and Traffic Manager state are not reconstructed',
                              'same failures do not prove the same causes']}
    try:
        for command in plan['commands']:
            loc, rot = command['transform']['location'], command['transform']['rotation']
            point = carla.Transform(carla.Location(x=loc[0], y=loc[1], z=loc[2]),
                                    carla.Rotation(pitch=rot[0], yaw=rot[1], roll=rot[2]))
            actor = world.try_spawn_actor(library.find(command['blueprint']['id']), point)
            blockers.append(actor)
            statuses.append({'spawned': actor is not None, 'actor_id': actor.id if actor else None})
        world.tick()
        def apply(commands, tick):
            replies = client.apply_batch_sync(commands, tick)
            actual_responses.extend({'actor_id': int(item.actor_id), 'error': str(item.error)} for item in replies)
            return actual_responses
        execution = execute_failed_spawn_batch(plan, frame=lambda: world.get_snapshot().frame,
            make_spawn=lambda command: build_carla_spawn(command, carla=carla, blueprint_library=library,
                                                        target_tm_port=args.tm_port),
            apply_batch=apply)
        result.update(status='matched', blockers=statuses, actual_responses=actual_responses, execution=execution)
        if args.height_probe:
            result['height_probe'] = []
            for lift in (.2, .5, 1.):
                variants = copy.deepcopy(plan['commands'])
                for command in variants:
                    command['transform']['location'][2] += lift
                before = world.get_snapshot().frame
                commands = [build_carla_spawn(command, carla=carla, blueprint_library=library,
                                               target_tm_port=args.tm_port) for command in variants]
                replies = client.apply_batch_sync(commands, False)
                after = world.get_snapshot().frame
                observed = [{'actor_id': int(item.actor_id), 'error': str(item.error)} for item in replies]
                successful = [item['actor_id'] for item in observed if not item['error']]
                try:
                    if before != after or len(observed) != len(variants):
                        raise RuntimeError('height-probe frame or response count differs')
                    result['height_probe'].append({'z_offset_m': lift, 'responses': observed,
                                                   'frame_before': before, 'frame_after': after})
                finally:
                    if successful:
                        # The actors were spawned by this dedicated probe.
                        client.apply_batch_sync([carla.command.DestroyActor(ident) for ident in successful], False)
                world.tick()
    except Exception as exc:
        result.update(status='failed', blockers=statuses, actual_responses=actual_responses,
                      error='{}: {}'.format(type(exc).__name__, exc))
        raise
    finally:
        for actor in blockers:
            if actor is not None:
                actor.destroy()
        with args.output.open('x') as out:
            json.dump(result, out, indent=2, allow_nan=False)
            out.write('\n')
    print(json.dumps({'status': result['status'], 'output': str(args.output), 'training_ready': False}))


if __name__ == '__main__':
    main()
