#!/usr/bin/env python3
"""Audit dynamic actor coverage in the original branch against its source trace."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.dynamic_actor_coverage import compare_actor_coverage


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pair', required=True, type=Path)
    parser.add_argument('--source-trace', required=True, type=Path)
    parser.add_argument('--radius-m', type=float, default=100.)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    pair = json.loads(args.pair.read_text())
    if (pair.get('schema') != 'feedback-partial-reconstruction-pair-merged-v1' or
            pair.get('training_ready') is not False or
            pair.get('source_trace_sha256') != sha(args.source_trace)):
        raise ValueError('incompatible pair or source trace')
    _, frames, _ = read_trace(args.source_trace)
    by_frame = {row['frame']: row for row in frames}
    if len(by_frame) != len(frames):
        raise ValueError('duplicate trace frame')
    anchor = pair['candidate_source_frame']
    expected = list(range(anchor - 20, anchor + 61, 2))
    if [row['original_source_frame'] for row in pair['samples']] != expected:
        raise ValueError('incomplete paired window')
    rows = []
    for sample in pair['samples']:
        frame = sample['original_source_frame']
        if frame not in by_frame:
            raise ValueError('source trace frame missing')
        rows.append({'frame': frame, 'relative_time_seconds': sample['relative_time_seconds'],
                     **compare_actor_coverage(by_frame[frame], sample['original'], args.radius_m)})
    matches = [a for row in rows for a in row['matched']]
    missing = [a for row in rows for a in row['missing']]
    result = {'scope': 'original event window dynamic actors versus same-episode trace; diagnostic only',
              'training_ready': False, 'pair_sha256': sha(args.pair), 'source_trace_sha256': sha(args.source_trace),
              'radius_xy_m': args.radius_m, 'samples': rows,
              'matched_actor_observations': len(matches), 'missing_actor_observations': len(missing),
              'frames_with_missing': sum(bool(row['missing']) for row in rows),
              'type_mismatches': sum(len(row['type_mismatches']) for row in rows),
              'max_position_error_m': max((a['position_error_m'] for a in matches), default=None),
              'max_velocity_error_mps': max((a['velocity_error_mps'] for a in matches), default=None),
              'limitations': ['trace enumeration and window actor reads are not atomic',
                  'horizontal radius is an audit choice, not a proven dataset inclusion rule',
                  'trace excludes some actor types and does not validate box geometry or metadata',
                  'static objects, target-branch coverage and scene reconstruction require separate checks']}
    with args.output.open('x') as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({key: result[key] for key in ('matched_actor_observations', 'missing_actor_observations',
          'frames_with_missing', 'type_mismatches', 'max_position_error_m', 'max_velocity_error_mps')}))


if __name__ == '__main__':
    main()
