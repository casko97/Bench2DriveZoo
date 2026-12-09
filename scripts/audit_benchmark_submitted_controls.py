#!/usr/bin/env python3
"""Audit frame alignment of a closed benchmark trace's submitted controls."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_submitted_control_audit import audit_submitted_controls
from feedback_pipeline.benchmark_trace_compare import read_trace

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('trace')
parser.add_argument('--output')
args = parser.parse_args()
records, frames, _ = read_trace(args.trace)
result = audit_submitted_controls(records, frames)
rendered = json.dumps(result, indent=2, allow_nan=False) + '\n'
if args.output:
    with open(args.output, 'x', encoding='utf-8') as stream:
        stream.write(rendered)
print(rendered, end='')
sys.exit(0 if result['valid'] else 1)
