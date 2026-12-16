#!/usr/bin/env python3
"""Compare portable traffic-light continuation across two disposable episodes."""
import argparse
import json
import math
from pathlib import Path
import subprocess
import tempfile

import carla


def observation(world):
    result = {}
    for light in world.get_actors().filter('traffic.traffic_light*'):
        location = light.get_location()
        key = tuple(round(v, 2) for v in (location.x, location.y, location.z))
        if key in result:
            raise ValueError('traffic light locations are ambiguous')
        result[key] = (str(light.get_state()), light.is_frozen(), light.get_elapsed_time())
    if not result:
        raise ValueError('no traffic lights observed')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--helper', type=Path, required=True)
    parser.add_argument('--build-id', required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--warmup', type=int, default=230)
    parser.add_argument('--follow', type=int, default=80)
    args = parser.parse_args()
    if args.output.exists() or not 1 <= args.warmup <= 1000 or not 1 <= args.follow <= 1000:
        raise ValueError('invalid output or frame count')
    client = carla.Client('127.0.0.1', args.port)
    client.set_timeout(90)
    world = client.get_world()
    settings = world.get_settings()
    if not settings.synchronous_mode or abs(settings.fixed_delta_seconds - .05) > 1e-8:
        raise ValueError('dedicated synchronous 20 Hz world required')
    for _ in range(args.warmup):
        world.tick()
    before = world.get_snapshot().frame
    with tempfile.TemporaryDirectory(prefix='portable-light-probe-') as tmp:
        checkpoint = Path(tmp) / 'lights.msgpack'
        subprocess.run([str(args.helper), str(args.port), 'export', str(checkpoint), args.build_id], check=True)
        size = checkpoint.stat().st_size
        if world.get_snapshot().frame != before:
            raise RuntimeError('source advanced during export')
        source = []
        for _ in range(args.follow):
            world.tick()
            source.append(observation(world))
        world = client.reload_world(False)
        settings = world.get_settings()
        if not settings.synchronous_mode or abs(settings.fixed_delta_seconds - .05) > 1e-8:
            raise RuntimeError('target world did not preserve settings')
        subprocess.run([str(args.helper), str(args.port), 'import', str(checkpoint), args.build_id], check=True)
        errors = []
        max_elapsed = 0.0
        for offset, expected in enumerate(source, 1):
            world.tick()
            actual = observation(world)
            if expected.keys() != actual.keys():
                raise ValueError('light topology differs')
            for key, (state, frozen, elapsed) in expected.items():
                target_state, target_frozen, target_elapsed = actual[key]
                difference = abs(elapsed - target_elapsed)
                max_elapsed = max(max_elapsed, difference)
                if state != target_state or frozen != target_frozen or not math.isfinite(difference) or difference > .001:
                    errors.append({'offset': offset, 'location': key, 'source': [state, frozen, elapsed],
                                   'target': [target_state, target_frozen, target_elapsed]})
        result = {'training_ready': False, 'source_frame': before, 'warmup_ticks': args.warmup,
                  'follow_ticks': args.follow, 'light_count': len(source[0]), 'checkpoint_bytes': size,
                  'maximum_elapsed_error_seconds': max_elapsed, 'errors': errors,
                  'scope': 'one map and same server build across separate episodes; no scenario or TM state'}
        args.output.write_text(json.dumps(result, indent=2, allow_nan=False))
        print(json.dumps({'errors': len(errors), 'light_count': result['light_count'],
                          'maximum_elapsed_error_seconds': max_elapsed}))
        if errors:
            raise RuntimeError('portable traffic-light continuation differed')


if __name__ == '__main__':
    main()
