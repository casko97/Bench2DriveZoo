#!/usr/bin/env python3
"""Assess existing full-benchmark PDM comparison reports without rerunning CARLA."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.pdm_comparison_assessment import assess_comparisons


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--comparison-dir', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    names = ('prefix', 'pdm_controls', 'actor_motion', 't_junction', 'triggerer', 'lane',
             'route_completion', 'in_route')
    reports, hashes = {}, {}
    for name in names:
        path = args.comparison_dir / (name + '_comparison.json')
        if path.is_file():
            raw = path.read_bytes()
            reports[name] = json.loads(raw)
            hashes[name] = hashlib.sha256(raw).hexdigest()
    result = assess_comparisons(reports)
    result['report_sha256'] = hashes
    with args.output.open('x') as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write('\n')
    print(json.dumps({'status': result['status'], 'reasons': result['reasons']}))
    return 0 if result['status'] == 'observed_checks_passed' else 1


if __name__ == '__main__':
    sys.exit(main())
