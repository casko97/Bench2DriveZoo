#!/usr/bin/env python3
"""Exercise the direct parked-vehicle batch path on a disposable CARLA server."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla
from leaderboard.scenarios.route_scenario import RouteScenario
from leaderboard.utils import parked_vehicles
from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from feedback_pipeline.benchmark_parked_trace import ParkedVehicleTrace
from feedback_pipeline.benchmark_trace import BenchmarkTrace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=False)
    trace = BenchmarkTrace(args.output_dir / 'parked_trace.jsonl')
    report = {'scope': 'controlled live RouteScenario parked batch trace', 'success': False, 'error': None,
              'limitations': ['not a Bench2Drive route or full RouteScenario initialization',
                  'method boundaries and Python-list snapshots do not capture raw batch responses',
                  'slot and actor-list observations are not atomic',
                  'other direct batch calls and ScenarioRunner state are not captured']}
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    original_settings, ego, route = None, None, None
    try:
        world = client.get_world()
        original_settings = world.get_settings()
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = .05
        world.apply_settings(settings)
        world = client.load_world('Town02', reset_settings=False)
        CarlaDataProvider.set_client(client)
        CarlaDataProvider.set_world(world)
        point = world.get_map().get_spawn_points()[0]
        ego = world.try_spawn_actor(world.get_blueprint_library().find('vehicle.audi.tt'), point)
        if ego is None:
            raise RuntimeError('ego test vehicle spawn failed')
        CarlaDataProvider.register_actor(ego, point)
        world.tick()
        route = object.__new__(RouteScenario)
        route.client = client
        route._parked_ids = []
        route.remove_all_actors = lambda: None
        route.occupied_parking_locations = []
        # Town02 has no supplied parked-vehicle list; inject one synthetic slot.
        mesh = parked_vehicles.Town12[0]['mesh']
        slot = {'location': [point.location.x + 30.0, point.location.y, point.location.z + 2.0],
                'rotation': [0.0, 0.0, 0.0], 'mesh': mesh}
        route.available_parking_locations = [slot]
        def context():
            snapshot = world.get_snapshot()
            return {'frame': snapshot.frame, 'elapsed_seconds': snapshot.timestamp.elapsed_seconds}
        # Mirror the evaluator's existing generic worker wrapper.
        original_worker = RouteScenario.spawn_parked_vehicles
        def traced_worker(self, *worker_args, **worker_kwargs):
            trace.emit('scenario_worker_begin', method='spawn_parked_vehicles', **context())
            try:
                return original_worker(self, *worker_args, **worker_kwargs)
            finally:
                trace.emit('scenario_worker_end', method='spawn_parked_vehicles', **context())
        RouteScenario.spawn_parked_vehicles = traced_worker
        ParkedVehicleTrace(trace, context).install(RouteScenario)
        print('Exercising real parked-vehicle batch method...', flush=True)
        route.spawn_parked_vehicles(ego)
        parked_ids = list(route._parked_ids)
        if len(parked_ids) != 1 or route.available_parking_locations:
            raise RuntimeError('synthetic parked slot did not produce one returned actor ID')
        world.tick()
        observed = {a.id for a in world.get_actors().filter('static.prop.*')}
        if parked_ids[0] not in observed:
            raise RuntimeError('parked actor was not observed after a tick')
        route.spawn_parked_vehicles(ego)
        report.update(parked_actor_ids=parked_ids, parked_ids_observed_after_tick=sorted(set(parked_ids) & observed),
                      remaining_slots=len(route.available_parking_locations))
    except Exception as exc:
        report['error'] = {'type': type(exc).__name__, 'message': str(exc)}
        raise
    finally:
        try:
            if route is not None and route._parked_ids:
                client.apply_batch_sync([carla.command.DestroyActor(actor_id) for actor_id in route._parked_ids], False)
                route._parked_ids.clear()
            if ego is not None and ego.is_alive:
                ego.destroy()
            if CarlaDataProvider.get_world() is not None:
                CarlaDataProvider.cleanup()
            if original_settings is not None:
                client.get_world().apply_settings(original_settings)
        finally:
            try:
                trace.close()
            finally:
                (args.output_dir / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    rows = [json.loads(line) for line in (args.output_dir / 'parked_trace.jsonl').read_text().splitlines()]
    errors = [row for row in rows if row['kind'] == 'trace_error']
    starts = [row for row in rows if row['kind'] == 'parked_spawn_begin']
    ends = [row for row in rows if row['kind'] == 'parked_spawn_end']
    if (errors or len(starts) != 2 or len(ends) != 2 or rows[-1].get('kind') != 'trace_complete' or
            rows[-1].get('dropped') != 0 or [r['call_id'] for r in starts] != [r['call_id'] for r in ends] or
            starts[0]['observation']['available_slots']['count'] != 1 or
            ends[0]['observation']['parked_actor_ids']['items'] != report['parked_actor_ids'] or
            ends[0]['observation']['available_slots']['count'] != 0 or
            starts[1]['observation']['available_slots']['count'] != 0 or
            any(r['method_error'] is not None for r in ends)):
        report['error'] = {'type': 'TraceValidationError', 'message': 'parked trace observations differ'}
        (args.output_dir / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
        raise RuntimeError(report['error']['message'])
    report.update(parked_begin_count=2, parked_end_count=2, trace_errors=0,
                  existing_worker_wrapper_exercised=True, success=True)
    (args.output_dir / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print('Controlled parked-vehicle batch trace passed.', flush=True)


if __name__ == '__main__':
    main()
