"""Exercise the background TM proxy against a dedicated disposable server."""
import argparse
import json
from pathlib import Path

import carla

from feedback_pipeline.benchmark_background_tm_trace import BackgroundTrafficManagerTrace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--tm-port', type=int, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--confirm-dedicated-server', action='store_true', required=True)
    args = parser.parse_args()
    if args.output.exists():
        raise FileExistsError(args.output)
    client = carla.Client('localhost', args.port)
    client.set_timeout(90)
    world = client.get_world()
    settings = world.get_settings()
    original_sync, original_delta = settings.synchronous_mode, settings.fixed_delta_seconds
    manager = client.get_trafficmanager(args.tm_port)
    actor = None
    records = []

    class Sink:
        def emit(self, kind, **fields):
            records.append(dict(kind=kind, **fields))

    def context():
        snapshot = world.get_snapshot()
        return {'frame': snapshot.frame, 'elapsed_seconds': snapshot.timestamp.elapsed_seconds}

    try:
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = .05
        world.apply_settings(settings)
        manager.set_synchronous_mode(True)
        manager.set_random_device_seed(0)
        blueprint = world.get_blueprint_library().filter('vehicle.*')[0]
        for spawn in world.get_map().get_spawn_points():
            actor = world.try_spawn_actor(blueprint, spawn)
            if actor is not None:
                break
        if actor is None:
            raise RuntimeError('no spawn point available')
        actor.set_autopilot(True, args.tm_port)
        world.tick()
        traced = BackgroundTrafficManagerTrace(Sink(), context).proxy(manager)
        traced.auto_lane_change(actor, False)
        traced.update_vehicle_lights(actor, True)
        traced.distance_to_leading_vehicle(actor, 10.0)
        traced.vehicle_lane_offset(actor, .1)
        traced.set_desired_speed(actor, 20.0)
        world.tick()
        if any(row['kind'] == 'trace_error' or row.get('method_error') for row in records):
            raise RuntimeError('trace or TM call failed: {}'.format(records))
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open('x', encoding='utf-8') as stream:
            json.dump({'scope': 'live TM proxy probe, not full route or replay', 'records': records}, stream, indent=2)
    finally:
        if actor is not None:
            actor.set_autopilot(False, args.tm_port)
            actor.destroy()
        manager.set_synchronous_mode(False)
        settings = world.get_settings()
        settings.synchronous_mode, settings.fixed_delta_seconds = original_sync, original_delta
        world.apply_settings(settings)


if __name__ == '__main__':
    main()
