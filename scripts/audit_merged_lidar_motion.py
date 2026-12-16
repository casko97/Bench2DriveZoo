#!/usr/bin/env python3
"""Measure sampled dynamic-actor movement across merged LiDAR half-sweeps."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ('merge-report', 'source-trace', 'target-trace', 'output'):
        p.add_argument('--' + arg, required=True, type=Path)
    args = p.parse_args()
    report_bytes = args.merge_report.read_bytes()
    report = json.loads(report_bytes)
    def digest(path):
        return hashlib.sha256(path.read_bytes()).hexdigest()
    if (report.get('schema') != 'feedback-diagnostic-merged-lidar-v1' or report.get('training_ready') is not False or
            report.get('source_trace_sha256') != digest(args.source_trace) or
            report.get('target_trace_sha256') != digest(args.target_trace)):
        raise ValueError('merge report or traces differ')
    _, source_frames, _ = read_trace(args.source_trace)
    _, target_frames, settings = read_trace(args.target_trace)
    if settings.get('control_replay_source_sha256') != report['source_trace_sha256']:
        raise ValueError('target source mismatch')
    worlds = [{r['frame']: r for r in frames} for frames in (source_frames, target_frames)]
    results = []
    for sample in report['samples']:
        sf, tf = sample['source_frame'], sample['target_frame']
        branches = {}
        for label, frames, number in (('original', worlds[0], sf), ('diagnostic', worlds[1], tf)):
            old, new = frames[number-1], frames[number]
            if old['end_frame'] != number-1 or new['end_frame'] != number or old['failures'] or new['failures']:
                raise ValueError('invalid world observations')
            def dynamic(frame):
                rows = [a for a in frame['actors'] if a['id'] != frame['ego_id'] and
                        a['type'].startswith(('vehicle.', 'walker.pedestrian.'))]
                indexed = {a['id']: a for a in rows}
                if len(rows) != len(indexed):
                    raise ValueError('duplicate actor id')
                return indexed
            a, b = dynamic(old), dynamic(new)
            motions, mismatch = [], []
            for actor_id in sorted(a.keys() & b.keys()):
                x, y = a[actor_id], b[actor_id]
                if (x['type'], x['role']) != (y['type'], y['role']):
                    mismatch.append(actor_id)
                    continue
                motions.append({'id': actor_id, 'type': x['type'],
                    'displacement_m': math.dist(x['transform']['location'], y['transform']['location'])})
            branches[label] = {'observed_actor_motion': motions, 'only_previous_ids': sorted(a.keys()-b.keys()),
                'only_current_ids': sorted(b.keys()-a.keys()), 'type_or_role_mismatch_ids': mismatch}
        results.append({'source_frame': sf, 'relative_seconds': sample['relative_seconds'], 'branches': branches})
    all_motion = {branch: [a['displacement_m'] for s in results
                          for a in s['branches'][branch]['observed_actor_motion']]
                  for branch in ('original', 'diagnostic')}
    output = {'scope': 'sampled actor-origin displacement over adjacent 0.05 s sweeps',
              'training_ready': False, 'merge_report_sha256': hashlib.sha256(report_bytes).hexdigest(),
              'samples': results,
              'max_displacement_m': {k: max(v) if v else None for k, v in all_motion.items()},
              'limitations': ['actor origins and ID/type/role are sampled; identity and cast-time poses are not proven',
                  'rotation and deformation within actors are not quantified',
                  'actor appearance or disappearance is recorded but not motion-compensated',
                  'displacement does not itself measure point-cloud error or dataset equivalence']}
    with args.output.open('x') as out:
        json.dump(output, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'samples': len(results), 'max_displacement_m': output['max_displacement_m']}))


if __name__ == '__main__':
    main()
