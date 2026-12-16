#!/usr/bin/env python3
"""Audit sampled actor movement across source-only LiDAR half-sweeps."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.lidar_capture import decode_lidar_points


def sha(data):
    return hashlib.sha256(data).hexdigest()


def dynamic(world):
    actors = [a for a in world['actors'] if a['id'] != world['ego_id'] and
              a['type'].startswith(('vehicle.', 'walker.pedestrian.'))]
    result = {a['id']: a for a in actors}
    if len(result) != len(actors):
        raise ValueError('duplicate actor id')
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--merge-report', required=True, type=Path)
    p.add_argument('--source-trace', required=True, type=Path)
    p.add_argument('--output', required=True, type=Path)
    args = p.parse_args()
    raw = args.merge_report.read_bytes()
    report = json.loads(raw)
    digest = sha(args.source_trace.read_bytes())
    if (report.get('schema') != 'feedback-source-merged-lidar-diagnostic-v1' or
            report.get('training_ready') is not False or report.get('source_trace_sha256') != digest):
        raise ValueError('merge report or source trace mismatch')
    _, frames, _ = read_trace(args.source_trace)
    worlds = {r['frame']: r for r in frames}
    results = []
    for sample in report['samples']:
        n = sample['source_frame']
        if sample['file'] != '{:08d}_source.npy'.format(n):
            raise ValueError('unexpected cloud file')
        data = (args.merge_report.parent / sample['file']).read_bytes()
        if sha(data) != sample['sha256'] or len(decode_lidar_points(data)) != sample['points']:
            raise ValueError('merged cloud integrity mismatch')
        old, new = worlds[n - 1], worlds[n]
        if old['end_frame'] != n - 1 or new['end_frame'] != n or old['failures'] or new['failures']:
            raise ValueError('invalid world observations')
        a, b = dynamic(old), dynamic(new)
        motion, mismatch = [], []
        for actor_id in sorted(a.keys() & b.keys()):
            x, y = a[actor_id], b[actor_id]
            if (x['type'], x['role']) != (y['type'], y['role']):
                mismatch.append(actor_id)
            else:
                motion.append({'id': actor_id, 'type': x['type'],
                               'displacement_m': math.dist(x['transform']['location'], y['transform']['location'])})
        results.append({'source_frame': n, 'relative_time_seconds': sample['relative_time_seconds'],
                        'observed_actor_motion': motion, 'only_previous_ids': sorted(a.keys() - b.keys()),
                        'only_current_ids': sorted(b.keys() - a.keys()), 'type_or_role_mismatch_ids': mismatch})
    if sha(args.source_trace.read_bytes()) != digest:
        raise ValueError('source trace changed during audit')
    values = [actor['displacement_m'] for sample in results for actor in sample['observed_actor_motion']]
    output = {'scope': 'sampled actor-origin displacement over adjacent 0.05 s source sweeps',
              'training_ready': False, 'merge_report_sha256': sha(raw), 'source_trace_sha256': digest,
              'samples': results, 'max_displacement_m': max(values) if values else None,
              'limitations': ['episode-local actor IDs are not identity proof',
                              'actor rotation, deformation and cast-time poses are not measured',
                              'displacement does not establish point-cloud error or dataset equivalence']}
    with args.output.open('x') as out:
        json.dump(output, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'samples': len(results), 'max_displacement_m': output['max_displacement_m']}))


if __name__ == '__main__':
    main()
