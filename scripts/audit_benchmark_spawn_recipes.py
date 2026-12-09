#!/usr/bin/env python3
import argparse
import json
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_spawn_recipe_audit import audit_spawn_recipes
from feedback_pipeline.benchmark_trace_compare import read_trace

parser = argparse.ArgumentParser(description='Audit observed provider spawn recipe records.')
parser.add_argument('trace')
parser.add_argument('--output')
args = parser.parse_args()
records, _, _ = read_trace(args.trace)
report = audit_spawn_recipes(records)
text = json.dumps(report, indent=2, allow_nan=False) + '\n'
if args.output:
    with open(args.output, 'x', encoding='utf-8') as stream:
        stream.write(text)
print(text, end='')
sys.exit(0 if report['single_spawn_calls'] and report['all_single_spawns_paired'] else 1)
