#!/usr/bin/env python3
"""Attach verified merged LiDAR files to a diagnostic reconstruction pair."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.lidar_capture import decode_lidar_points


def sha(data):
    return hashlib.sha256(data).hexdigest()


def attach(pair, pair_digest, report, root):
    if (pair.get('schema') != 'feedback-partial-reconstruction-pair-v1' or pair.get('training_ready') is not False or
            report.get('schema') != 'feedback-partial-pair-merged-lidar-v1' or
            report.get('training_ready') is not False or report.get('pair_sha256') != pair_digest):
        raise ValueError('incompatible pair and merged LiDAR report')
    result = copy.deepcopy(pair)
    samples = report.get('samples', [])
    if len(samples) != len(result['samples']) or len(samples) != 41:
        raise ValueError('incomplete merged LiDAR samples')
    for pair_row, merged_row in zip(result['samples'], samples):
        if (pair_row['original_source_frame'] != merged_row['original_source_frame'] or
                pair_row['target_frame'] != merged_row['target_frame'] or
                abs(pair_row['relative_time_seconds'] - merged_row['relative_time_seconds']) > 1e-8):
            raise ValueError('merged LiDAR sample is not aligned with the pair')
        for branch in ('original', 'reconstructed'):
            metadata = merged_row['branches'][branch]
            filename = metadata['file']
            if not isinstance(filename, str) or Path(filename).name != filename:
                raise ValueError('invalid merged LiDAR filename')
            path = root / filename
            data = path.read_bytes()
            points = decode_lidar_points(data)
            if sha(data) != metadata['sha256'] or len(points) != metadata['points']:
                raise ValueError('merged LiDAR artifact mismatch')
            pair_row[branch]['merged_lidar'] = {'path': str(path.resolve()), 'sha256': metadata['sha256'],
                                               'points': metadata['points'],
                                               'coordinate_system': report['coordinate_system']}
    result['schema'] = 'feedback-partial-reconstruction-pair-merged-v1'
    result['merged_lidar_report_sha256'] = sha(json.dumps(report, sort_keys=True, separators=(',', ':'),
                                                           allow_nan=False).encode())
    result['limitations'] = [x for x in result['limitations'] if x != 'LiDAR half-sweeps are not yet merged']
    result['limitations'].append('merged LiDAR uses sampled ego motion; moving actors and per-ray timing are not compensated')
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--pair', required=True, type=Path)
    p.add_argument('--merged-dir', required=True, type=Path)
    p.add_argument('--output', required=True, type=Path)
    args = p.parse_args()
    pair_raw = args.pair.read_bytes()
    report_raw = (args.merged_dir / 'report.json').read_bytes()
    result = attach(json.loads(pair_raw), sha(pair_raw), json.loads(report_raw), args.merged_dir)
    # Preserve the digest of the actual report file, rather than its canonical form.
    result['merged_lidar_report_sha256'] = sha(report_raw)
    with args.output.open('x') as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'samples': len(result['samples']), 'training_ready': False, 'output': str(args.output)}))


if __name__ == '__main__':
    main()
