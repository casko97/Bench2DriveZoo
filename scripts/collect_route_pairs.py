#!/usr/bin/env python3
"""Collect VAD/PDM training pairs for a list of benchmark routes, unattended.

    python scripts/collect_route_pairs.py --settings machine.json --routes bench2drive220.xml --output OUT

Run the same command again to continue. With several GPUs, start one process
per GPU with its own --shard I/N, --gpu, --port and --tm-port; they may share
OUTPUT. The finished dataset is OUTPUT/dataset. Exit code 1 means that some
routes failed and will be tried again by the next run.
"""
import argparse
import json
from pathlib import Path
import signal
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from feedback_pipeline.route_collection import (FINISHED, LowDiskSpace, RouteCollector, combine, load_settings,
                                                plan_routes, read_routes, summarize, write_json)


NEEDS_CORRECTION = ('needs_correction', 'needs_correction')  # Outcome and folder; kept out of the training data.


def stop(number, frame):
    raise SystemExit(128 + number)  # Lets the running step stop its own CARLA.


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--settings', required=True, type=Path, help='paths on this machine; see collection_settings.example.json')
    p.add_argument('--routes', required=True, type=Path)
    p.add_argument('--output', required=True, type=Path)
    p.add_argument('--route-ids', nargs='+', help='only these routes')
    p.add_argument('--shard', default='1/1', help='I/N: the I-th of N parts')
    p.add_argument('--gpu', type=int, default=0)
    p.add_argument('--port', type=int, default=45000)
    p.add_argument('--tm-port', type=int, default=46000)
    p.add_argument('--max-seconds', type=float, default=3600., help='limit for recording one route')
    p.add_argument('--min-free-gb', type=float, default=20.)
    p.add_argument('--keep-raw', action='store_true', help='keep all raw images, about 2.5 GB per event')
    p.add_argument('--dry-run', action='store_true', help='check the settings and print the order')
    p.add_argument('--combine-only', action='store_true', help='rebuild OUTPUT/dataset, for example after moving it')
    args = p.parse_args()
    if args.combine_only:
        print(combine(args.output), 'clips,', combine(args.output, *NEEDS_CORRECTION), 'clips that need a better correction')
        return 0
    settings = load_settings(args.settings)
    routes = plan_routes(read_routes(args.routes), args.route_ids, tuple(int(v) for v in args.shard.split('/')))
    collector = RouteCollector(ROOT, args.output, args.routes, settings, args.port, args.tm_port, args.gpu,
                               args.max_seconds, args.keep_raw, args.min_free_gb)
    waiting = [r for r in routes if collector.status(r).get('outcome') not in FINISHED]
    print('{} routes, {} still to do: {}'.format(len(routes), len(waiting), ' '.join(
        '{}({})'.format(r['id'], r['town']) for r in waiting)), flush=True)
    if args.dry_run:
        return 0
    signal.signal(signal.SIGTERM, stop)
    failed = 0
    for number, route in enumerate(waiting, 1):
        try:
            status = collector.collect(route)
        except LowDiskSpace as exc:
            print('Stopped: {}'.format(exc), flush=True)
            failed += 1
            break
        if status is None:
            print('[{}/{}] {}: done or in progress in another process'.format(number, len(waiting), route['id']), flush=True)
            continue
        failed += status['outcome'] == 'failed'
        print('[{}/{}] {} {} {}: {} {} {}'.format(number, len(waiting), route['id'], route['town'], '+'.join(
            route['scenarios']), status['outcome'], status['reason'], status['seconds']), flush=True)
    combine(args.output)
    combine(args.output, *NEEDS_CORRECTION)
    summary = summarize(args.output)
    write_json(args.output / 'summary.json', summary)
    print(json.dumps(summary, indent=1))
    return int(failed > 0)


if __name__ == '__main__':
    sys.exit(main())
