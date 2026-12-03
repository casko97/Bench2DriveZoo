#!/usr/bin/env python3
"""Exercise observed ScenarioRunner provider calls on a disposable CARLA server."""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from srunner.scenarioconfigs.scenario_configuration import ActorConfigurationData
from feedback_pipeline.benchmark_provider_trace import ProviderMutationTrace
from feedback_pipeline.benchmark_trace import BenchmarkTrace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--tm-port', type=int, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=False)
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    original_settings = None
    trace = BenchmarkTrace(args.output_dir / 'provider_trace.jsonl')
    report = {'scope': 'controlled live ScenarioRunner provider trace', 'success': False, 'error': None,
              'limitations': ['not a Bench2Drive route or policy rollout',
                  'provider boundaries do not capture all CARLA calls or raw batch response details',
                  'pool and frame observations are not atomic and do not prove mutation timing',
                  'returned actor IDs do not establish controller or ScenarioRunner state']}
    tm = None
    try:
        original_settings = client.get_world().get_settings()
        settings = client.get_world().get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = .05
        client.get_world().apply_settings(settings)
        world = client.load_world('Town02', reset_settings=False)
        tm = client.get_trafficmanager(args.tm_port)
        tm.set_synchronous_mode(True)
        tm.set_random_device_seed(0)
        CarlaDataProvider.set_client(client)
        CarlaDataProvider.set_world(world)
        CarlaDataProvider.set_traffic_manager_port(args.tm_port)
        def context():
            snapshot = world.get_snapshot()
            return {'frame': snapshot.frame, 'elapsed_seconds': snapshot.timestamp.elapsed_seconds}
        observer = ProviderMutationTrace(trace, context)
        observer.install(CarlaDataProvider)
        points = world.get_map().get_spawn_points()
        second = next(point for point in points[1:] if point.location.distance(points[0].location) > 40)
        print('Exercising provider batch spawn and removals...', flush=True)
        actors = CarlaDataProvider.request_new_batch_actors('vehicle.audi.tt', 2, [points[0], second],
                                                            autopilot=False, random_location=False, tick=True)
        if len(actors) != 2:
            raise RuntimeError('provider did not return two spawned actors')
        first_id, second_id = actors[0].id, actors[1].id
        CarlaDataProvider.remove_actor_by_id(first_id)
        CarlaDataProvider.remove_actors_in_surrounding(actors[1].get_location(), 4.0)
        world.tick()
        configured = ActorConfigurationData('vehicle.audi.tt', points[0], rolename='scenario', autopilot=False)
        configured_actors = CarlaDataProvider.request_new_actors([configured], tick=True)
        if len(configured_actors) != 1:
            raise RuntimeError('configured provider batch did not return one actor')
        third_id = configured_actors[0].id
        CarlaDataProvider.remove_actor_by_id(third_id)
        pool_after = sorted(CarlaDataProvider._carla_actor_pool.keys())
        world.tick()
        surviving_ids = {actor.id for actor in world.get_actors().filter('vehicle.*')}
        spawned_ids = {first_id, second_id, third_id}
        if pool_after or spawned_ids & surviving_ids:
            raise RuntimeError('controlled spawned actors still appear after removal')
        report.update(spawned_actor_ids=[first_id, second_id, third_id], pool_after=pool_after,
                      survivors_among_spawned=sorted(spawned_ids & surviving_ids))
    except Exception as exc:
        report['error'] = {'type': type(exc).__name__, 'message': str(exc)}
        raise
    finally:
        try:
            if CarlaDataProvider.get_world() is not None:
                CarlaDataProvider.cleanup()
            if tm is not None:
                tm.set_synchronous_mode(False)
            if original_settings is not None:
                client.get_world().apply_settings(original_settings)
        finally:
            try:
                trace.close()
            finally:
                (args.output_dir / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    rows = [json.loads(line) for line in (args.output_dir / 'provider_trace.jsonl').read_text().splitlines()]
    errors = [row for row in rows if row['kind'] == 'trace_error']
    starts = [row for row in rows if row['kind'] == 'provider_mutation_begin']
    ends = [row for row in rows if row['kind'] == 'provider_mutation_end']
    expected = {'request_new_batch_actors': 1, 'request_new_actors': 1, 'handle_actor_batch': 2,
                'remove_actor_by_id': 2, 'remove_actors_in_surrounding': 1}
    by_id = {row['call_id']: row for row in starts}
    paired = {row['call_id']: row for row in ends}
    nested = [row for row in starts if row['method'] == 'handle_actor_batch']
    invalid = (errors or len(starts) != 7 or len(ends) != 7 or len(by_id) != 7 or len(paired) != 7 or
               Counter(row['method'] for row in starts) != expected or set(by_id) != set(paired) or
               not rows or rows[-1].get('kind') != 'trace_complete' or rows[-1].get('dropped') != 0 or
               any(paired[ident]['method'] != row['method'] or paired[ident]['error'] is not None or
                   paired[ident]['parent_call_id'] != row['parent_call_id'] or
                   paired[ident]['frame'] < row['frame'] for ident, row in by_id.items()) or
               any(row['parent_call_id'] not in by_id or
                   by_id[row['parent_call_id']]['method'] not in ('request_new_actors', 'request_new_batch_actors')
                   for row in nested))
    if invalid:
        report['success'] = False
        report['error'] = {'type': 'TraceValidationError', 'message': 'provider trace events missing or instrumentation errors present'}
        (args.output_dir / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
        raise RuntimeError(report['error']['message'])
    report.update(provider_begin_count=len(starts), provider_end_count=len(ends), trace_errors=len(errors), success=True)
    (args.output_dir / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print('Controlled provider tracing passed.', flush=True)


if __name__ == '__main__':
    main()
