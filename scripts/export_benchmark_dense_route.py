#!/usr/bin/env python3
"""Export the route recorded in one closed benchmark trace for a policy worker."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_trace_compare import read_trace
from feedback_pipeline.controlled_route import deserialize_dense_route

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--trace', required=True, type=Path)
parser.add_argument('--output', required=True, type=Path)
args = parser.parse_args()
digest = hashlib.sha256(args.trace.read_bytes()).hexdigest()
records, _, _ = read_trace(args.trace)
if hashlib.sha256(args.trace.read_bytes()).hexdigest() != digest:
    raise ValueError('trace changed while reading')
routes = [row['route'] for row in records if row.get('kind') == 'dense_route']
if len(routes) != 1:
    raise ValueError('trace must contain exactly one dense benchmark route')
deserialize_dense_route(routes[0], lambda location, rotation: (location, rotation), lambda value: value)
data = (json.dumps(routes[0], sort_keys=True, allow_nan=False, separators=(',', ':')) + '\n').encode()
with args.output.open('xb') as stream:
    stream.write(data)
print(json.dumps({'output': str(args.output), 'points': len(routes[0]), 'trace_sha256': digest,
                  'route_sha256': hashlib.sha256(data).hexdigest(),
                  'scope': 'saved benchmark route; no scenario or checkpoint validation'}))
