#!/usr/bin/env python3
"""Audit same-event crossing context and PDM pedestrian observations."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from feedback_pipeline.benchmark_pdm_context import audit_event_crossing_context


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--event', type=Path, required=True)
    parser.add_argument('--rollout', type=Path, required=True)
    parser.add_argument('--source-walker-id', type=int, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = audit_event_crossing_context(json.loads(args.event.read_text()),
                                          json.loads(args.rollout.read_text()), args.source_walker_id)
    args.output.write_text(json.dumps(result, indent=2, sort_keys=True) + '\n')
    print(json.dumps({'observations_consistent': result['observations_consistent'],
                      'training_ready': result['training_ready'], 'reasons': result['reasons']}))


if __name__ == '__main__':
    main()
