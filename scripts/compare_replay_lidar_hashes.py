#!/usr/bin/env python3
"""Compare source and replay LiDAR trace hashes at aligned control frames."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('--source-trace', type=Path, required=True)
p.add_argument('--target-trace', type=Path, required=True)
p.add_argument('--candidate', type=int, required=True)
p.add_argument('--output', type=Path, required=True)
args = p.parse_args()
digest = hashlib.sha256(args.source_trace.read_bytes()).hexdigest()
source, _, source_settings = read_trace(args.source_trace)
target, _, target_settings = read_trace(args.target_trace)
if (target_settings.get('control_replay_source_sha256') != digest or
        source_settings.get('diagnostic_lidar') is not True or target_settings.get('diagnostic_lidar') is not True):
    raise ValueError('source association or LiDAR configuration mismatch')
a = {r['frame']: r for r in source if r['kind'] == 'observation'}
b = {r['frame']: r for r in target if r['kind'] == 'observation'}
markers = [r for r in target if r['kind'] == 'replayed_control']
if not markers or any(v['source_frame'] != u['source_frame']+1 or v['frame'] != u['frame']+1
                      for u, v in zip(markers, markers[1:])):
    raise ValueError('missing or nonconsecutive control mapping')
rows = []
for marker in markers:
    sf, tf = marker['source_frame'], marker['frame']
    x, y = a[sf]['sensors']['LIDAR_TOP'], b[tf]['sensors']['LIDAR_TOP']
    if x['frame'] != sf or y['frame'] != tf or x['dtype'] != 'float32' or y['dtype'] != 'float32':
        raise ValueError('LiDAR sensor timing or type mismatch')
    rows.append({'source_frame': sf, 'target_frame': tf, 'source_shape': x['shape'], 'target_shape': y['shape'],
                 'source_sha256': x['sha256'], 'target_sha256': y['sha256'], 'exact_match': x['sha256'] == y['sha256']})
candidate = [x for x in rows if x['source_frame'] == args.candidate]
if len(candidate) != 1:
    raise ValueError('candidate missing or ambiguous')
report = {'scope': 'LiDAR input bytes in recorded-control replay, not pointwise or simulator-state validation',
          'training_ready': False, 'frames': len(rows), 'exact_matches': sum(r['exact_match'] for r in rows),
          'candidate': candidate[0], 'first_difference': next((x for x in rows if not x['exact_match']), None),
          'per_frame': rows, 'limitations': ['different hashes do not quantify point differences',
              'matching hashes do not establish hidden simulator or scenario state',
              'source and replay sensor configurations are declared, not independently verified']}
with args.output.open('x') as out:
    json.dump(report, out, indent=2, allow_nan=False)
    out.write('\n')
print(json.dumps({k: v for k, v in report.items() if k != 'per_frame'}))
