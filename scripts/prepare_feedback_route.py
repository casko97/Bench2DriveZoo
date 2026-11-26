#!/usr/bin/env python3
"""Create a one-route experiment from an existing benchmark and VAD results."""
import argparse
import hashlib
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.route_candidate import select_route


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--routes', required=True)
    parser.add_argument('--results', required=True)
    parser.add_argument('--route-id', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--report', help='optional JSON provenance report; must not already exist')
    args = parser.parse_args()
    routes, results = Path(args.routes).resolve(strict=True), Path(args.results).resolve(strict=True)
    result_bytes = results.read_bytes()
    records = json.loads(result_bytes)['_checkpoint']['records']
    selected, report = select_route(routes.read_bytes(), args.route_id, records)
    output = Path(args.output).resolve()
    report_path = Path(args.report).resolve() if args.report else None
    if report_path == output or (report_path is not None and report_path.exists()):
        raise ValueError('report path must be distinct and not already exist')
    output.parent.mkdir(parents=True, exist_ok=True)
    if report_path is not None:
        report_path.parent.mkdir(parents=True, exist_ok=True)
    with output.open('xb') as handle:
        handle.write(selected)
    report.update(source_routes=str(routes), results_file=str(results),
                  results_sha256=hashlib.sha256(result_bytes).hexdigest(), selected_routes=str(output))
    text = json.dumps(report, indent=2, allow_nan=False) + '\n'
    if report_path is not None:
        with report_path.open('x', encoding='utf-8') as handle:
            handle.write(text)
    print(text, end='')


if __name__ == '__main__':
    main()
