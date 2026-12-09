#!/usr/bin/env python3
import argparse
import json
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_batch_rpc_audit import audit_batch_rpc
from feedback_pipeline.benchmark_trace_compare import read_trace

parser = argparse.ArgumentParser(description='Audit observed CARLA batch calls.')
parser.add_argument('trace')
parser.add_argument('--output')
args = parser.parse_args()
records, _, _ = read_trace(args.trace)
report = audit_batch_rpc(records)
text = json.dumps(report, indent=2, allow_nan=False) + '\n'
if args.output:
    with open(args.output, 'x', encoding='utf-8') as stream:
        stream.write(text)
print(text, end='')
sys.exit(0 if report['recorded_batch_fields_complete'] else 1)
