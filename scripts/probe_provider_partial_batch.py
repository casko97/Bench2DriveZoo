#!/usr/bin/env python3
"""Exercise the real provider with an intentionally partially failed batch."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from feedback_pipeline.controlled_provider_batch_probe import BatchClientProbe, correlate_batch_responses
from feedback_pipeline.provider_batch_fix import install as install_fix
from feedback_pipeline.benchmark_provider_batch_fix_trace import ProviderBatchFixTrace
from feedback_pipeline.benchmark_provider_trace import ProviderMutationTrace


def xyz(value):
    return None if value is None else [value.x, value.y, value.z]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--tm-port', type=int, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    parser.add_argument('--fix', action='store_true', help='install the source-guarded batch registration fix')
    parser.add_argument('--trace-fix', action='store_true', help='exercise fix and provider tracing together')
    args = parser.parse_args()
    if args.trace_fix and not args.fix:
        parser.error('--trace-fix requires --fix')
    if args.output.exists():
        raise FileExistsError(args.output)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    world = client.get_world()
    original_settings = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode, settings.fixed_delta_seconds = True, .05
    tm, blocker, spawned_ids = None, None, set()
    report = {'scope': 'controlled partial provider batch; not a replayable benchmark journal',
              'fix_enabled': args.fix, 'trace_fix_enabled': args.trace_fix, 'cases': [], 'failure': None,
              'limitations': ['single controlled blueprint and two-command partial failures',
                  'client proxy and extra reads can change timing',
                  'provider results and same-frame reads do not prove complete simulator state',
                  'no VAD, full scenario, collision validation or replay']}
    try:
        world.apply_settings(settings)
        world = client.load_world('Town02', reset_settings=False)
        tm = client.get_trafficmanager(args.tm_port)
        tm.set_synchronous_mode(True)
        tm.set_random_device_seed(0)
        CarlaDataProvider.set_client(client)
        CarlaDataProvider.set_world(world)
        CarlaDataProvider.set_traffic_manager_port(args.tm_port)
        trace_records = []
        class Sink:
            def emit(self, kind, **fields):
                trace_records.append(dict(kind=kind, **fields))
        def context():
            snapshot = world.get_snapshot()
            return {'frame': snapshot.frame, 'elapsed_seconds': snapshot.timestamp.elapsed_seconds}
        provider_trace = ProviderMutationTrace(Sink(), context) if args.trace_fix else None
        if args.fix:
            observer = ProviderBatchFixTrace(Sink(), context, provider_trace.current_call_id) if args.trace_fix else None
            report['verified_source_hashes'] = install_fix(CarlaDataProvider, carla, observer)
        if args.trace_fix:
            provider_trace.install(CarlaDataProvider)
        points = world.get_map().get_spawn_points()
        blocked = points[0]
        free = next(point for point in points[1:] if point.location.distance(blocked.location) > 40)
        free2 = next(point for point in points[1:] if point.location.distance(blocked.location) > 40 and
                     point.location.distance(free.location) > 20)
        blocker = world.try_spawn_actor(world.get_blueprint_library().find('vehicle.audi.tt'), blocked)
        if blocker is None:
            raise RuntimeError('could not spawn blocking actor')
        world.tick()
        for requested_tick, failed_index in ((False, 0), (True, 0), (False, 1), (True, 1)):
            proxy = BatchClientProbe(client, lambda: world.get_snapshot().frame)
            CarlaDataProvider.set_client(proxy)
            before = world.get_snapshot().frame
            spawn_points = [blocked, free] if failed_index == 0 else [free, blocked]
            returned = CarlaDataProvider.request_new_batch_actors(
                'vehicle.audi.tt', 2, spawn_points, autopilot=False, random_location=False,
                rolename='background', tick=requested_tick)
            after = world.get_snapshot().frame
            CarlaDataProvider.set_client(client)
            if len(proxy.calls) != 1 or len(proxy.calls[0].get('responses', [])) != 2:
                raise RuntimeError('expected one two-command batch response')
            call = proxy.calls[0]
            responses = call['responses']
            correlation = correlate_batch_responses(call['commands'], responses, [actor.id for actor in returned])
            successful_index = 1 - failed_index
            if (not responses[failed_index]['error'] or responses[successful_index]['error'] or
                    responses[successful_index]['actor_id'] <= 0):
                raise RuntimeError('did not observe the intended failure and success')
            success_id = responses[successful_index]['actor_id']
            spawned_ids.add(success_id)
            if any(actor.id != success_id for actor in returned):
                raise RuntimeError('provider returned an unexpected actor ID')
            expected = call['commands'][successful_index]['transform']['location']
            cache_before_tick = {str(actor.id): xyz(CarlaDataProvider.get_location(actor)) for actor in returned}
            pool_before_tick = sorted(CarlaDataProvider._carla_actor_pool)
            world.tick()
            successful_actor = world.get_actor(success_id)
            if successful_actor is None:
                raise RuntimeError('successful batch actor unavailable after tick')
            physical_location = xyz(successful_actor.get_location())
            cache_after_world_tick = {str(actor.id): xyz(CarlaDataProvider.get_location(actor)) for actor in returned}
            CarlaDataProvider.on_carla_tick()
            cache_after_provider_update = {str(actor.id): xyz(CarlaDataProvider.get_location(actor)) for actor in returned}
            report['cases'].append({'requested_tick': requested_tick, 'failed_command_index': failed_index,
                'frame_before': before, 'frame_after': after,
                'batch': call, 'response_correlation': correlation, 'returned_actor_ids': [actor.id for actor in returned],
                'successful_response_actor_id': success_id, 'expected_successful_command_location': expected,
                'provider_cached_locations_before_extra_tick': cache_before_tick,
                'provider_pool_ids_before_extra_tick': pool_before_tick,
                'successful_actor_location_after_extra_tick': physical_location,
                'provider_cached_locations_after_world_tick': cache_after_world_tick,
                'provider_cached_locations_after_provider_update': cache_after_provider_update,
                'cache_matches_actor_after_provider_update':
                    None if not returned else cache_after_provider_update[str(success_id)] == physical_location,
                'cached_location_matches_successful_command':
                    None if not returned else cache_before_tick[str(success_id)] == expected})
            if args.fix and returned and not report['cases'][-1]['cached_location_matches_successful_command']:
                raise RuntimeError('fixed provider registered the wrong cached location')
            if not successful_actor.destroy():
                raise RuntimeError('failed to destroy test actor')
            spawned_ids.discard(success_id)
            world.tick()
            # Reset private provider bookkeeping after the deliberately unusual
            # partial batch; the blocker was not registered with the provider.
            with CarlaDataProvider._lock:
                CarlaDataProvider._actor_velocity_map.clear()
                CarlaDataProvider._actor_location_map.clear()
                CarlaDataProvider._actor_transform_map.clear()
                CarlaDataProvider._carla_actor_pool.clear()
        if args.fix:
            report['uniform_cases'] = []
            for mode, requested_tick in (('all_success', False), ('all_success', True),
                                         ('all_fail', False), ('all_fail', True)):
                proxy = BatchClientProbe(client, lambda: world.get_snapshot().frame)
                CarlaDataProvider.set_client(proxy)
                returned = CarlaDataProvider.request_new_batch_actors(
                    'vehicle.audi.tt', 2, [free, free2] if mode == 'all_success' else [blocked, blocked],
                    autopilot=False, random_location=False, rolename='background', tick=requested_tick)
                CarlaDataProvider.set_client(client)
                if len(proxy.calls) != 1:
                    raise RuntimeError('expected one uniform batch')
                call = proxy.calls[0]
                correlation = correlate_batch_responses(call['commands'], call['responses'], [a.id for a in returned])
                success = [row for row in correlation if not row['error']]
                if len(success) != (2 if mode == 'all_success' else 0):
                    raise RuntimeError('uniform batch did not produce intended results')
                spawned_ids.update(row['actor_id'] for row in success)
                cached = {str(actor.id): xyz(CarlaDataProvider.get_location(actor)) for actor in returned}
                matches = {str(row['actor_id']): cached[str(row['actor_id'])] ==
                           call['commands'][row['command_index']]['transform']['location']
                           for row in success if row['returned']}
                if not all(matches.values()):
                    raise RuntimeError('uniform batch registered wrong cached location')
                report['uniform_cases'].append({'mode': mode, 'requested_tick': requested_tick,
                    'batch': call, 'response_correlation': correlation, 'returned_actor_ids': [a.id for a in returned],
                    'cached_locations': cached, 'cached_locations_match': matches})
                world.tick()
                for row in success:
                    actor = world.get_actor(row['actor_id'])
                    if actor is None or not actor.destroy():
                        raise RuntimeError('failed to destroy uniform-batch actor')
                    spawned_ids.discard(row['actor_id'])
                world.tick()
                with CarlaDataProvider._lock:
                    CarlaDataProvider._actor_velocity_map.clear()
                    CarlaDataProvider._actor_location_map.clear()
                    CarlaDataProvider._actor_transform_map.clear()
                    CarlaDataProvider._carla_actor_pool.clear()
        if args.trace_fix:
            starts = [row for row in trace_records if row['kind'] == 'provider_batch_fix_begin']
            ends = [row for row in trace_records if row['kind'] == 'provider_batch_fix_end']
            outer = [row for row in trace_records if row['kind'] == 'provider_mutation_begin' and
                     row['method'] == 'request_new_batch_actors']
            if (len(starts) != 8 or len(ends) != 8 or len(outer) != 8 or
                    {row['call_id'] for row in starts} != {row['call_id'] for row in ends} or
                    {row['parent_call_id'] for row in starts} != {row['call_id'] for row in outer} or
                    any(row['kind'] == 'trace_error' or row.get('method_error') is not None for row in trace_records)):
                raise RuntimeError('fix/provider trace records missing or failed')
            report['trace_records'] = trace_records
    except Exception as exc:
        report['failure'] = {'type': type(exc).__name__, 'message': str(exc)}
        raise
    finally:
        try:
            CarlaDataProvider.set_client(client)
            for ident in spawned_ids:
                actor = world.get_actor(ident)
                if actor is not None and actor.is_alive:
                    actor.destroy()
            if blocker is not None and blocker.is_alive:
                blocker.destroy()
            CarlaDataProvider.cleanup()
            if tm is not None:
                tm.set_synchronous_mode(False)
            client.get_world().apply_settings(original_settings)
        finally:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            with args.output.open('x', encoding='utf-8') as stream:
                json.dump(report, stream, indent=2, allow_nan=False)
                stream.write('\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
