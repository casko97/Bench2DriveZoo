#!/usr/bin/env python3
"""Capture direct background RPC returns in a controlled CARLA scene."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla
from srunner.scenarios.background_activity import BackgroundBehavior
from feedback_pipeline.benchmark_background_rpc_trace import BackgroundRpcTrace
from feedback_pipeline.benchmark_trace import BenchmarkTrace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--tm-port', type=int, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=False)
    trace = BenchmarkTrace(args.output_dir / 'background_trace.jsonl')
    report = {'scope': 'controlled live background RPC-result trace', 'success': False, 'error': None,
              'limitations': ['not a Bench2Drive route or full BackgroundBehavior initialization',
                  'Python-visible return values do not prove complete hidden server or TM state',
                  'observed actor liveness and frame boundaries are not atomic',
                  'other direct actor destruction paths and ScenarioRunner state are not captured']}
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(360)
    original_settings, tm, actors = None, None, []
    try:
        world = client.get_world()
        original_settings = world.get_settings()
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = .05
        world.apply_settings(settings)
        world = client.load_world('Town02', reset_settings=False)
        tm = client.get_trafficmanager(args.tm_port)
        tm.set_synchronous_mode(True)
        tm.set_random_device_seed(0)
        def context():
            snapshot = world.get_snapshot()
            return {'frame': snapshot.frame, 'elapsed_seconds': snapshot.timestamp.elapsed_seconds}
        observer = BackgroundRpcTrace(trace, context)
        source_sha256 = observer.install(BackgroundBehavior)
        behavior = object.__new__(BackgroundBehavior)
        behavior._tm_port = args.tm_port
        removed = []
        # Exercise the actual _destroy_actor method while deliberately replacing
        # unrelated scenario bookkeeping; this is not a full scenario instance.
        behavior._remove_actor_info = lambda actor: removed.append(actor.id)
        bp = world.get_blueprint_library().find('vehicle.audi.tt')
        points = world.get_map().get_spawn_points()
        first = world.try_spawn_actor(bp, points[0])
        if first is None:
            raise RuntimeError('first test vehicle spawn failed')
        actors.append(first)
        world.tick()
        first_id = first.id
        print('Exercising source-guarded background RPC capture...', flush=True)
        behavior._destroy_actor(first)
        second_point = next(point for point in points[1:] if point.location.distance(points[0].location) > 40)
        second = world.try_spawn_actor(bp, second_point)
        if second is None:
            raise RuntimeError('second test vehicle spawn failed')
        actors.append(second)
        world.tick()
        second_id = second.id
        # Exercise the already-dead case. The real method ignores RuntimeError
        # and does not expose a failed destroy response to this wrapper.
        if not second.destroy():
            raise RuntimeError('could not arrange already-dead case')
        behavior._destroy_actor(second)
        world.tick()
        surviving = {a.id for a in world.get_actors().filter('vehicle.*')}
        if removed != [first_id, second_id] or {first_id, second_id} & surviving:
            raise RuntimeError('test bookkeeping or observed world actor set differs')
        report.update(actor_ids=[first_id, second_id], bookkeeping_actor_ids=removed,
                      survivors_among_test_actors=sorted({first_id, second_id} & surviving))
    except Exception as exc:
        report['error'] = {'type': type(exc).__name__, 'message': str(exc)}
        raise
    finally:
        try:
            for actor in actors:
                if actor.is_alive:
                    actor.destroy()
            if tm is not None:
                tm.set_synchronous_mode(False)
            if original_settings is not None:
                client.get_world().apply_settings(original_settings)
        finally:
            try:
                trace.close()
            finally:
                (args.output_dir / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    rows = [json.loads(line) for line in (args.output_dir / 'background_trace.jsonl').read_text().splitlines()]
    errors = [row for row in rows if row['kind'] == 'trace_error']
    starts = [row for row in rows if row['kind'] == 'background_rpc_begin']
    ends = [row for row in rows if row['kind'] == 'background_rpc_end']
    if (errors or len(starts) != 2 or len(ends) != 2 or rows[-1].get('kind') != 'trace_complete' or
            rows[-1].get('dropped') != 0 or [r['call_id'] for r in starts] != [r['call_id'] for r in ends] or
            [r['actor']['id'] for r in starts] != report['actor_ids'] or
            [r['actor']['alive'] for r in starts] != [True, False] or
            [r['actor']['alive'] for r in ends] != [False, False] or
            any(r['method_error'] is not None for r in ends) or
            ends[0]['autopilot'].get('response') != {'value': None, 'type': 'NoneType'} or
            ends[0]['destroy'].get('response') != {'value': True, 'type': 'bool'}):
        report['error'] = {'type': 'TraceValidationError', 'message': 'background trace observations differ'}
        (args.output_dir / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
        raise RuntimeError(report['error']['message'])
    report.update(background_begin_count=2, background_end_count=2, trace_errors=0, success=True,
                  source_sha256=source_sha256, first_autopilot=ends[0]['autopilot'],
                  first_destroy=ends[0]['destroy'], already_dead_autopilot=ends[1]['autopilot'],
                  already_dead_destroy=ends[1]['destroy'],
                  already_dead_swallowed_runtime_error=ends[1]['swallowed_runtime_error'],
                  actor_alive_before=[True, False], actor_alive_after=[False, False])
    (args.output_dir / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    print('Controlled background RPC capture passed.', flush=True)


if __name__ == '__main__':
    main()
